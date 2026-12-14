#include <WiFi.h>
#include <WiFiMulti.h>
#include <WebServer.h>
#include <uri/UriBraces.h>
#include "api.h"
#include "secrets.h"
#include "gpio_bridge.h"

static WebServer server(80);
static WiFiMulti wifiMulti;

// Reads the {channel} path segment captured by UriBraces.
// Returns false if it's missing/out of [1, RELAY_COUNT].
static bool resolveChannel(uint8_t &channel) {
  long value = server.pathArg(0).toInt(); // extracts the first path argument (the {channel} segment) and converts it to an integer
  if (value < 1 || value > RELAY_CHANNELS) { // Checks if the value is within the valid range of relay channels (1 to RELAY_COUNT)
    return false;
  }
  channel = static_cast<uint8_t>(value); // converts the long value to uint8_t and assigns it to the channel reference
  return true;
}

static void sendInvalidChannel() {
  server.send(400, "application/json", "{\"error\":\"invalid channel\"}");
}

static void handleStatus() {
  uint8_t channel;
  if (!resolveChannel(channel)) {
    sendInvalidChannel();
    return;
  }
  String body = String("{\"status\":\"ok\",\"relay\":") + channel + ",\"state\":\"" + relayStatus(channel) + "\"}";
  server.send(200, "application/json", body);
}

static void handleRelayOn() {
  uint8_t channel;
  if (!resolveChannel(channel)) {
    sendInvalidChannel();
    return;
  }
  setRelayState(channel, true);
  Serial.println(channel, BIN);
  server.send(200, "application/json", String("{\"relay\":") + channel + ",\"state\":\"on\"}");
}

static void handleRelayOff() {
  uint8_t channel;
  if (!resolveChannel(channel)) {
    sendInvalidChannel();
    return;
  }
  setRelayState(channel, false);
  server.send(200, "application/json", String("{\"relay\":") + channel + ",\"state\":\"off\"}");
}

static void handleRelayPulse() {
  uint8_t channel;
  if (!resolveChannel(channel)) {
    sendInvalidChannel();
    return;
  }
  pulseRelay(channel);
  server.send(200, "application/json", String("{\"relay\":") + channel + ",\"state\":\"pulsed\"}");
}

static void handleNotFound() {
  server.send(404, "application/json", "{\"error\":\"not found\"}");
}

void apiSetup() {
  WiFi.mode(WIFI_STA);
  for (const WifiCredential &cred : WIFI_CREDENTIALS) {
    wifiMulti.addAP(cred.ssid, cred.password);
  }
  Serial.print("Connecting to WiFi");
  while (wifiMulti.run() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.printf("Connected to %s. IP: %s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());

  server.on(UriBraces("/status/{}"), HTTP_GET, handleStatus);
  server.on(UriBraces("/relay/on/{}"), HTTP_GET, handleRelayOn);
  server.on(UriBraces("/relay/off/{}"), HTTP_GET, handleRelayOff);
  server.on(UriBraces("/relay/pulse/{}"), HTTP_GET, handleRelayPulse);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("HTTP server started on port 80");
}

void apiLoop() {
  server.handleClient();
}
