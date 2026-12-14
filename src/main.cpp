#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <WiFi.h>
#include <lvgl.h>
#include "FT6336U.h"
#include "api.h"
#include "gpio_bridge.h"

// LCD SPI pins confirmed from the vendor's TFT_eSPI setup file for this exact board
// (FNK0104S_4.0_320x480_ST7796.h) - no MISO wired, no dedicated reset pin.
static const int8_t TFT_CS_PIN = 10;
static const int8_t TFT_MOSI_PIN = 11;
static const int8_t TFT_SCLK_PIN = 12;
static const int8_t TFT_DC_PIN = 46;
static const int8_t TFT_BL_PIN = 45;

// Touch chip (FT6336U) I2C pins - same bus the MCP23017 relay chips use.
static const int8_t TOUCH_SDA_PIN = 16;
static const int8_t TOUCH_SCL_PIN = 15;
static const int8_t TOUCH_RST_PIN = 18; // FT6336U reset pin is wired to the board, but not used in this project. The touch controller is reset by the ESP32 S3 chip itself on boot.
static const int8_t TOUCH_INT_PIN = 17; // FT6336U interrupt pin is not used in this project, but it is wired to the board.

static const uint16_t SCREEN_WIDTH = 320;
static const uint16_t SCREEN_HEIGHT = 480;
static const uint16_t DRAW_BUF_LINES = 40; // rows of the screen held in the LVGL draw buffer

static const uint8_t RELAY_TILE_COUNT = 32; // one MCP23017 chip is currently wired = 16 channels

// --- Display objects ---
// Arduino_GFX splits "how to send bytes" from "what bytes this chip wants":
//   bus = the ESP32 side: which GPIO pins, which SPI hardware unit (HSPI). Knows nothing
//         about what chip is listening on the other end.
//   gfx = the ST7796 side: knows the ST7796's specific init sequence, rotation commands,
//         address-window commands etc. Delegates the actual byte-sending to `bus`.
// Both are declared as POINTERS to generic base classes (Arduino_DataBus*, Arduino_GFX*)
// rather than the concrete classes (Arduino_ESP32SPI, Arduino_ST7796). This is partly
// convention (swap the concrete type on this one line later without touching anything
// else that uses `gfx`), and partly a hard requirement for `gfx`: Arduino_GFX is an
// abstract class (it has "= 0" methods with no implementation), so you're not allowed to
// create a plain Arduino_GFX object at all - only a pointer to a finished subclass like
// Arduino_ST7796 is possible.
// ips=true (4th arg to Arduino_ST7796) sends the ST7796_INVON command - this specific
// physical panel needs display inversion on for colors to render correctly; found by
// testing, matches the vendor's own TFT_eSPI setup file's TFT_INVERSION_ON.
static Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC_PIN, TFT_CS_PIN, TFT_SCLK_PIN, TFT_MOSI_PIN, GFX_NOT_DEFINED, HSPI, false);
static Arduino_GFX *gfx = new Arduino_ST7796(bus, GFX_NOT_DEFINED, 0, true, SCREEN_WIDTH, SCREEN_HEIGHT);

static FT6336U touchController(TOUCH_SDA_PIN, TOUCH_SCL_PIN, TOUCH_RST_PIN, TOUCH_INT_PIN); // The touch controller is on the same I2C bus as the MCP23017 relay chips, so it shares the SDA/SCL pins.

static lv_disp_draw_buf_t drawBuf; // LVGL display buffer structure, which points to the actual pixel buffer (lvBuf) and tracks its size and state. The buffer is used by LVGL to draw graphics before sending them to the display.
static lv_color_t lvBuf[SCREEN_WIDTH * DRAW_BUF_LINES]; // LVGL pixel buffer, which holds a portion of the screen's pixel data (in LVGL's color format) before it is flushed to the display. The size of this buffer is determined by the screen width and the number of lines specified by DRAW_BUF_LINES.

// Keeps a handle to every tile button so refreshHomeTiles() can recolor them later
// without having to search for them. Index i holds the tile for relay (i + 1).
static lv_obj_t *relayTiles[RELAY_TILE_COUNT];

// Shows the device's IP address at the top of the screen, so you can read it off the
// panel instead of digging through the serial monitor to find it.
static lv_obj_t *ipLabel;

// LVGL calls this function itself, whenever it has finished drawing something into its
// internal RAM buffer (lvBuf) and decides it's time to actually show it on the real
// screen. `area` is the rectangle that changed; `colorP` points at the actual pixel
// colors LVGL just computed. This is the one place the "LVGL world" and the
// "Arduino_GFX/real display world" actually meet - we just hand the pixels over to
// `gfx` (which sends them out over SPI through `bus`), then tell LVGL we're done so it
// can reuse that chunk of lvBuf for the next region.
static void displayFlush(lv_disp_drv_t *dispDrv, const lv_area_t *area, lv_color_t *colorP) {
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;

  gfx->draw16bitRGBBitmap(area->x1, area->y1, (uint16_t *)&colorP->full, w, h);

  lv_disp_flush_ready(dispDrv); // tells LVGL "pixels are sent, this buffer chunk is free again"
}

// LVGL calls this one too, on its own schedule (about every 30ms, per LV_INDEV_DEF_READ_PERIOD
// in lv_conf.h) - it's asking "is anything touched right now?" We ask the real touch chip over
// I2C and fill in `data` with whatever it says. LVGL takes it from here: it figures out which
// widget is under that point and fires click/press events on its own.
static void touchpadRead(lv_indev_drv_t *indevDrv, lv_indev_data_t *data) {
  FT6336U_TouchPointType tp = touchController.scan();

  if (tp.touch_count == 0) {
    data->state = LV_INDEV_STATE_REL; // nothing touched = "released"
    return;
  }

  data->state = LV_INDEV_STATE_PR; // something touched = "pressed"
  data->point.x = tp.tp[0].x;
  data->point.y = tp.tp[0].y;
}

// Repaints every tile's background color (green = on, red = off) to match real hardware.
// Uses readAllRelayStates() instead of calling relayStatus() 16 times in a loop - with
// only one MCP23017 chip wired, all 16 relays live on just 2 physical registers
// (GPIOA covers 1-8, GPIOB covers 9-16), so reading each relay separately would mean
// re-fetching the exact same register byte over I2C up to 8 times redundantly.
// readAllRelayStates() fetches each register exactly once and does the per-relay bit
// math locally afterward - 2 real I2C transactions total, not 16.
static void refreshHomeTiles() {
  bool states[RELAY_TILE_COUNT];
  readAllRelayStates(states, RELAY_TILE_COUNT);

  for (uint8_t relayId = 1; relayId <= RELAY_TILE_COUNT; relayId++) {
    bool isOn = states[relayId - 1];
    lv_obj_set_style_bg_color(relayTiles[relayId - 1], isOn ? lv_palette_main(LV_PALETTE_GREEN) : lv_palette_main(LV_PALETTE_RED), 0);
  }
}

// An LVGL timer (registered in setup() with lv_timer_create) - LVGL calls this on its own
// every 500ms. Keeps tile colors live even if a relay is changed some other way, e.g.
// through the REST API running alongside this UI, not just through a tap here.
static void refreshTimerCb(lv_timer_t *timer) {
  refreshHomeTiles();
}

// Registered on every tile button in buildHomeScreen() with LV_EVENT_CLICKED - LVGL calls
// this whenever a tile is tapped (press + release without too much movement in between).
// `lv_event_get_user_data(e)` reads back the relayId number we stamped onto this specific
// button when it was created (see lv_obj_add_event_cb below) - that's the only thing
// connecting "which button got tapped" to "which relay this is."
static void tileEventCb(lv_event_t *e) {
  uint8_t relayId = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
  bool isOn = relayStatus(relayId) == "on"; // ask gpio_bridge for ground truth before flipping
  setRelayState(relayId, !isOn);
  refreshHomeTiles(); // repaint immediately instead of waiting up to 500ms for the timer
}

// Builds the single screen this UI has: a 4-per-row wrapping grid of 16 tappable tiles.
static void buildHomeScreen() {
  lv_obj_t *screen = lv_scr_act(); // the screen LVGL auto-creates at startup; we just style it
  lv_obj_set_flex_flow(screen, LV_FLEX_FLOW_ROW_WRAP); // lay children left-to-right, wrapping to a new row when a row fills up
  lv_obj_set_flex_align(screen, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
  lv_obj_set_style_pad_all(screen, 8, 0); // space between the tiles and the screen's edge
  lv_obj_set_style_pad_gap(screen, 6, 0); // space between neighboring tiles

  // Full width (100% of the screen) means nothing else fits on this row, so the flex-wrap
  // layout pushes every tile below it onto its own row underneath.
  ipLabel = lv_label_create(screen);
  lv_obj_set_width(ipLabel, LV_PCT(100));
  lv_obj_set_style_text_align(ipLabel, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(ipLabel, &lv_font_montserrat_24, 0);
  lv_label_set_text(ipLabel, "Connecting to WiFi...");

  for (uint8_t relayId = 1; relayId <= RELAY_TILE_COUNT; relayId++) {
    lv_obj_t *tile = lv_btn_create(screen); // a button widget, child of the screen
    lv_obj_set_size(tile, 70, 70);
    // Stamp this tile with its relayId as "user data" - this is what tileEventCb() reads
    // back later when the tile is tapped. Cast through uintptr_t because LVGL's user_data
    // slot is a void* (a generic pointer), and we're abusing it to carry a plain number
    // instead of a real pointer - storing the number itself inside the pointer-sized slot.
    lv_obj_add_event_cb(tile, tileEventCb, LV_EVENT_CLICKED, (void *)(uintptr_t)relayId);

    lv_obj_t *label = lv_label_create(tile); // a text label, child of the tile (drawn centered inside it)
    lv_obj_set_style_text_font(label, &lv_font_montserrat_24, 0);
    lv_label_set_text_fmt(label, "%d", relayId); // the VISIBLE number - independent of the "user data" number above, they just happen to match because we set both from the same relayId here
    lv_obj_center(label);

    relayTiles[relayId - 1] = tile; // remember this tile so refreshHomeTiles() can recolor it later
  }
}

void setup() {
  Serial.begin(115200);
  gpioBridgeSetup(); // starts the I2C bus the touch controller also shares

  // --- Display: configure pins + run the ST7796's init command sequence ---
  gfx->begin();
  pinMode(TFT_BL_PIN, OUTPUT); // backlight is just a plain GPIO switch, nothing to do with SPI,
  digitalWrite(TFT_BL_PIN, HIGH); // so it's handled separately rather than by gfx->begin()

  // --- Touch: reset the chip and start its side of the shared I2C bus ---
  touchController.begin();

  // --- LVGL glue: wire the generic LVGL engine to our two real hardware drivers above ---
  lv_init();
  lv_disp_draw_buf_init(&drawBuf, lvBuf, NULL, SCREEN_WIDTH * DRAW_BUF_LINES);

  // `static` here means "keep this alive after setup() returns" - lv_disp_drv_register()
  // keeps a pointer to this struct, so it can't be a normal local variable that gets
  // destroyed the moment setup() finishes.
  static lv_disp_drv_t dispDrv;
  lv_disp_drv_init(&dispDrv);
  dispDrv.hor_res = SCREEN_WIDTH;
  dispDrv.ver_res = SCREEN_HEIGHT;
  dispDrv.flush_cb = displayFlush; // "call THIS function whenever you need to push pixels out"
  dispDrv.draw_buf = &drawBuf;
  lv_disp_drv_register(&dispDrv); // LVGL now has a working screen

  static lv_indev_drv_t indevDrv;
  lv_indev_drv_init(&indevDrv);
  indevDrv.type = LV_INDEV_TYPE_POINTER;
  indevDrv.read_cb = touchpadRead; // "call THIS function whenever you need to check for touch"
  lv_indev_drv_register(&indevDrv); // LVGL now has a working input device

  // --- Build the actual UI, then start keeping it in sync with real hardware ---
  buildHomeScreen();
  refreshHomeTiles(); // paint correct colors immediately, don't wait for the first timer tick
  lv_timer_create(refreshTimerCb, 500, NULL); // re-check real relay states every 500ms

  // Render now, before the blocking WiFi connect inside apiSetup() below - otherwise the
  // screen would just sit blank/frozen for however long WiFi takes to connect.
  lv_timer_handler();

  apiSetup(); // blocks until WiFi connects, then starts the REST server
  lv_label_set_text(ipLabel, WiFi.localIP().toString().c_str());

  Serial.println("16-channel relay grid ready"); // one-time log - harmless even with no serial monitor open, unlike a print that fires on every tap/loop (that can eventually fill the USB output buffer and block - see gpio_bridge.cpp's history)
}

void loop() {
  apiLoop(); // services REST API requests
  // lv_timer_handler() is the one function that actually drives all of LVGL - it's what
  // internally calls displayFlush()/touchpadRead()/refreshTimerCb() when each is due.
  // Nothing in LVGL happens on its own; this has to be called repeatedly, forever.
  lv_timer_handler();
  delay(5);
}
