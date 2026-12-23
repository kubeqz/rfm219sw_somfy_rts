#include "spi_hal.h"

#include <Arduino.h>
#include <SPI.h>

#include "gpio_hal.h"

namespace
{
  constexpr uint8_t ClockPin = 2;
  constexpr uint8_t MosiPin = 3;
  constexpr uint8_t MisoPin = 4;
  constexpr uint8_t ChipSelectPin = 5;
  constexpr uint8_t FifoChipSelectPin = 7;

  constexpr uint32_t ClockHz = 200000;
  constexpr uint32_t ChipSelectSettleUs = 5;
  constexpr uint8_t AddressMask = 0x7F;
  constexpr uint8_t ReadFlag = 0x80;

  const SPISettings TransactionSettings(ClockHz, MSBFIRST, SPI_MODE0);
}

void SpiHal::begin()
{
  GpioHal::configureOutput(FifoChipSelectPin, true);
  GpioHal::configureOutput(ChipSelectPin, true);
  SPI.setSCK(ClockPin);
  SPI.setRX(MisoPin);
  SPI.setTX(MosiPin);
  SPI.setCS(ChipSelectPin);
  SPI.begin();
}

void SpiHal::writeRegister(uint8_t address, uint8_t value)
{
  GpioHal::writeLevel(ChipSelectPin, false);
  delayMicroseconds(ChipSelectSettleUs);
  SPI.beginTransaction(TransactionSettings);
  SPI.transfer(address & AddressMask);
  SPI.transfer(value);
  delayMicroseconds(ChipSelectSettleUs);
  SPI.endTransaction();
  GpioHal::writeLevel(ChipSelectPin, true);
  delayMicroseconds(ChipSelectSettleUs);
}

uint8_t SpiHal::readRegister(uint8_t address)
{
  GpioHal::writeLevel(ChipSelectPin, false);
  delayMicroseconds(ChipSelectSettleUs);
  SPI.beginTransaction(TransactionSettings);
  SPI.transfer(ReadFlag | (address & AddressMask));
  const uint8_t value = SPI.transfer(0x00);
  delayMicroseconds(ChipSelectSettleUs);
  SPI.endTransaction();
  GpioHal::writeLevel(ChipSelectPin, true);
  delayMicroseconds(ChipSelectSettleUs);
  return value;
}
