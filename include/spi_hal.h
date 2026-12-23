#pragma once

#include <cstdint>

class SpiHal
{
public:
  void begin();
  void writeRegister(uint8_t address, uint8_t value);
  uint8_t readRegister(uint8_t address);
};
