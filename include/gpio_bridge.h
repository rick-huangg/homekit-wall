#pragma once

#include <cstdint>
#include <Arduino.h>

enum class Mcp23017Port { A, B };

struct RelayLocation {
  uint8_t chipAddress;
  Mcp23017Port port;
  uint8_t bit;
};

static const uint8_t MCP23017_BASE_ADDRESS = 0x27; //address of the first MCP23017 chip on the I2C bus
static const uint8_t MCP23017_BASE_ADDRESS_2 = 0x20; //address of the second MCP23017 chip on the I2C bus
static const uint8_t PINS_PER_PORT = 8;
static const uint8_t PORTS_PER_CHIP = 2;
static const uint8_t PINS_PER_CHIP = PINS_PER_PORT * PORTS_PER_CHIP; // 16
static const uint8_t RELAY_CHANNELS= 32; // Total number of relay channels available

void gpioBridgeSetup();

RelayLocation decomposeRelay(uint8_t relayId);

void pulseRelay(uint8_t relayId);
void setRelayState(uint8_t relayId, bool state);
String relayStatus(uint8_t relayId);
void readAllRelayStates(bool *states, uint8_t count);