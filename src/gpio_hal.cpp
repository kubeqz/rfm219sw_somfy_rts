#include "gpio_hal.h"

#include <Arduino.h>

void GpioHal::configureInput(uint8_t pin)
{
  pinMode(pin, INPUT);
}

void GpioHal::configureOutput(uint8_t pin, bool initialHigh)
{
  digitalWrite(pin, initialHigh ? HIGH : LOW);
  pinMode(pin, OUTPUT);
}

bool GpioHal::readLevel(uint8_t pin)
{
  return digitalRead(pin) == HIGH;
}

void GpioHal::writeLevel(uint8_t pin, bool high)
{
  digitalWrite(pin, high ? HIGH : LOW);
}

void GpioHal::attachChangeInterrupt(uint8_t pin, InterruptHandler handler)
{
  attachInterrupt(digitalPinToInterrupt(pin), handler, CHANGE);
}

void GpioHal::detachChangeInterrupt(uint8_t pin)
{
  detachInterrupt(digitalPinToInterrupt(pin));
}
