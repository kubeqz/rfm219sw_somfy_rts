#pragma once

#include <cstdint>

class GpioHal
{
public:
  using InterruptHandler = void (*)();

  static void configureInput(uint8_t pin);
  static void configureOutput(uint8_t pin, bool initialHigh);
  static bool readLevel(uint8_t pin);
  static void writeLevel(uint8_t pin, bool high);
  static void attachChangeInterrupt(uint8_t pin, InterruptHandler handler);
  static void detachChangeInterrupt(uint8_t pin);
};
