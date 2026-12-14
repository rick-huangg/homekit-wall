#include "gpio_bridge.h"
#include <Wire.h>

// Constants for MCP23017 registers and relay control
static const uint8_t MCP23017_REG_IODIRA = 0x00;
static const uint8_t MCP23017_REG_IODIRB = 0x01;
static const uint8_t MCP23017_REG_GPIOA = 0x12;
static const uint8_t MCP23017_REG_GPIOB = 0x13;
static const uint8_t MCP23017_REG_OLATA = 0x14;
static const uint8_t MCP23017_REG_OLATB = 0x15;

static const uint16_t RELAY_PULSE_MS = 500;

// Physical I2C address of each MCP23017 chip, in chip-index order.
// Not sequential: the chips' A0/A1/A2 pins are strapped to fixed, unrelated addresses.
static const uint8_t CHIP_ADDRESSES[] = { MCP23017_BASE_ADDRESS, MCP23017_BASE_ADDRESS_2};
static const uint8_t CHIP_COUNT = sizeof(CHIP_ADDRESSES) / sizeof(CHIP_ADDRESSES[0]);

// Helper functions for MCP23017 I2C communication
// Each MCP23017 chip has two ports (A and B), with 8 pins each (8 bits).
// Each side contains an addressable register for direction (IODIR), output latch (OLAT), and GPIO state (GPIO).
// The registers are 8 bits wide and each bit indicating a pin 

// Write a value to a register of the MCP23017 chip
static void mcp23017WriteRegister(uint8_t chipAddress, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(chipAddress); //addresses the MCP23017 chip on the I2C bus and sends r/w (automatically assumes its write at first for arduino Wire library)
  Wire.write(reg); // tells the MCP23017 which register we want to write to
  Wire.write(value); //write the value to the register
  Wire.endTransmission(); //send and release the bus
}

// Read a value from a register of the MCP23017 chip
static uint8_t mcp23017ReadRegister(uint8_t chipAddress, uint8_t reg) {
  Wire.beginTransmission(chipAddress);
  Wire.write(reg); // tells the MCP23017 which register we want to read from
  Wire.endTransmission(false); //Flip  into read mode without releasing the bus (sends start bit)
  Wire.requestFrom(chipAddress, (uint8_t)1); //sends chip address and read bit, then reads 1 byte from the MCP23017
  return Wire.available() ? Wire.read() : 0; //Reads the register value or returns 0 if no data is available
}

// Determine the GPIO register (A or B) based on the port
static uint8_t gpioRegisterFor(Mcp23017Port port) {
  return port == Mcp23017Port::A ? MCP23017_REG_GPIOA : MCP23017_REG_GPIOB;
}

// relayId is a 1-indexed, human-facing channel number (channel 1 = first relay)
RelayLocation decomposeRelay(uint8_t relayId) {
  if (relayId == 0) {
    relayId = 1; // relayId is unsigned; relayId - 1 below would underflow to 255 instead of going negative
  }
  uint8_t index = relayId - 1; // 0-indexed relay index
  uint8_t chipIndex = index / PINS_PER_CHIP;// Determine which MCP23017 chip the relay is on
  uint8_t pinInChip = index % PINS_PER_CHIP;// Determine which pin on the chip the relay is connected to
  Mcp23017Port port = pinInChip < PINS_PER_PORT ? Mcp23017Port::A : Mcp23017Port::B; // Determine which port (A or B) the pin is on
  uint8_t bit = pinInChip % PINS_PER_PORT; // Determine which bit (0-7) on the port the pin corresponds to
  return RelayLocation{CHIP_ADDRESSES[chipIndex], port, bit};
}

// I2C pins for ESP32 (Specific to this LCD display board; may need to be changed for other boards)
static const uint8_t I2C_SDA_PIN = 16;
static const uint8_t I2C_SCL_PIN = 15;

// Initialize the MCP23017 chips and set all relay pins to output and off.
// The relay boards are active-low (pin driven LOW energizes the relay), so "off" is HIGH.
void gpioBridgeSetup() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000); // MCP23017 supports I2C fast mode (400kHz), not just the 100kHz default
  for (uint8_t chipIndex = 0; chipIndex < CHIP_COUNT; chipIndex++) {
    uint8_t chipAddress = CHIP_ADDRESSES[chipIndex];
    mcp23017WriteRegister(chipAddress, MCP23017_REG_IODIRA, 0x00); // Set all pins on port A as outputs (0 = output, 1 = input)
    mcp23017WriteRegister(chipAddress, MCP23017_REG_IODIRB, 0x00); // Set all pins on port B as outputs
    mcp23017WriteRegister(chipAddress, MCP23017_REG_OLATA, 0xFF); // Initialize all pins on port A to HIGH (off, since relays are active-low)
    mcp23017WriteRegister(chipAddress, MCP23017_REG_OLATB, 0xFF); // Initialize all pins on port B to HIGH (off)
  }
}

// Set the state of a relay (on/off) by updating the corresponding bit in the MCP23017 register.
// Relays are active-low: driving the pin LOW energizes the relay, HIGH de-energizes it.
void setRelayState(uint8_t relayId, bool state) {
  RelayLocation location = decomposeRelay(relayId);
  uint8_t gpioReg = gpioRegisterFor(location.port);
  uint8_t current = mcp23017ReadRegister(location.chipAddress, gpioReg);
  uint8_t updated = state ? (current & ~(1 << location.bit)) : (current | (1 << location.bit));
  mcp23017WriteRegister(location.chipAddress, gpioReg, updated);
}

// Pulse a relay on for a short duration and then turn it off
void pulseRelay(uint8_t relayId) {
  setRelayState(relayId, true);
  delay(RELAY_PULSE_MS);
  setRelayState(relayId, false);
}

// Get the current status of a relay (on/off)
String relayStatus(uint8_t relayId) {
  RelayLocation location = decomposeRelay(relayId);
  uint8_t gpioReg = gpioRegisterFor(location.port);
  uint8_t current = mcp23017ReadRegister(location.chipAddress, gpioReg);
  bool isOn = !((current >> location.bit) & 0x01); // relays are active-low: bit=0 (LOW) means on, bit=1 (HIGH) means off
  return isOn ? String("on") : String("off"); // using bool if true return "on", else return "off"
}

// Reads every relay's state with the minimum number of I2C transactions:
// each physical chip's GPIOA/GPIOB register is read once, not once per relay.
// states[i] holds relay (i+1)'s on/off state; states must have >= count entries.
void readAllRelayStates(bool *states, uint8_t count) {
  for (uint8_t chipIndex = 0; chipIndex < CHIP_COUNT; chipIndex++) {
    if (chipIndex * PINS_PER_CHIP >= count) break;

    uint8_t chipAddress = CHIP_ADDRESSES[chipIndex];
    uint8_t gpioA = mcp23017ReadRegister(chipAddress, MCP23017_REG_GPIOA);
    uint8_t gpioB = mcp23017ReadRegister(chipAddress, MCP23017_REG_GPIOB);

    for (uint8_t pinInChip = 0; pinInChip < PINS_PER_CHIP; pinInChip++) {
      uint8_t relayIndex = chipIndex * PINS_PER_CHIP + pinInChip; // 0-indexed
      if (relayIndex >= count) break;

      uint8_t registerValue = (pinInChip < PINS_PER_PORT) ? gpioA : gpioB;
      uint8_t bit = pinInChip % PINS_PER_PORT;
      states[relayIndex] = !((registerValue >> bit) & 0x01); // active-low: 0=on
    }
  }
}
