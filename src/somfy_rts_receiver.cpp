#include "somfy_rts_receiver.h"

#include <Arduino.h>

#include "gpio_hal.h"
#include "rf_profile.h"

namespace
{
  constexpr uint8_t RadioDataPin = 6;

  constexpr uint8_t GpoSelectRegister = 0x40;
  constexpr uint8_t Gpo4SelectMask = 0xC0;
  constexpr uint8_t ModeControlRegister = 0x47;
  constexpr uint8_t GoRxCommand = 0x08;
  constexpr uint8_t OperatingStateMask = 0xE0;
  constexpr uint8_t RxOperatingState = 0x80;
  constexpr uint32_t ModeSwitchDelayMs = 10;

  constexpr uint32_t CaptureIdleTimeoutUs = 12000;
  constexpr uint16_t MinPulsesToDecode = 4;
  constexpr uint32_t GlitchMaxUs = 100;
  constexpr uint32_t HalfSymbolMinUs = 500;
  constexpr uint32_t HalfSymbolMaxUs = 800;
  constexpr uint32_t HalfSymbolUs = 650;
  constexpr uint32_t PreambleMinUs = 2400;
  constexpr uint32_t PreambleMaxUs = 2700;
  constexpr uint32_t SoftwareSyncMinUs = 4700;
  constexpr uint32_t SoftwareSyncMaxUs = 5000;

  constexpr uint8_t KeyByte = 0;
  constexpr uint8_t ChecksumByte = 1;
  constexpr uint8_t CounterHighByte = 2;
  constexpr uint8_t CounterLowByte = 3;
  constexpr uint8_t ButtonIdByte = 4;
  constexpr uint8_t RemoteIdHighByte = 5;
  constexpr uint8_t RemoteIdLowByte = 6;
  constexpr uint8_t ConstantDataByte0 = 7;
  constexpr uint8_t ConstantDataByte1 = 8;
  constexpr uint8_t ConstantDataByte2 = 9;

  constexpr uint8_t ChecksumKey = 0xA3;
  constexpr uint8_t ChecksumMask = 0x0F;
  constexpr uint8_t ChecksumHighNibble = 0xF0;

  constexpr uint8_t TargetRemoteIdHigh = 0x9C;
  constexpr uint8_t TargetRemoteIdLow = 0x32;
}

SomfyRtsReceiver *SomfyRtsReceiver::s_activeReceiver = nullptr;

SomfyRtsReceiver::SomfyRtsReceiver()
    : m_pulseCount(0), m_lastEdgeUs(0), m_lastLevel(false),
      m_receptionPaused(false)
{
}

bool SomfyRtsReceiver::begin()
{
  m_spi.begin();

  if (!configureRadio())
  {
    return false;
  }

  GpioHal::configureInput(RadioDataPin);
  s_activeReceiver = this;
  startEdgeCapture();
  return true;
}

unsigned SomfyRtsReceiver::getRssi()
{
  const uint8_t rssi = m_spi.readRegister(0x45);
  return static_cast<unsigned>(rssi);
}

int16_t SomfyRtsReceiver::pollForButtonId()
{
  if (m_receptionPaused)
  {
    return NoButton;
  }

  if (m_pulseCount > 0)
  {
    return processCompletedCapture();
  }
  return NoButton;
}

void SomfyRtsReceiver::handleDataEdgeInterrupt()
{
  if (s_activeReceiver != nullptr)
  {
    s_activeReceiver->recordEdge();
  }
}

void SomfyRtsReceiver::recordEdge()
{
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - m_lastEdgeUs;
  const bool newLevel = GpioHal::readLevel(RadioDataPin);

  if (m_pulseCount < MaxCapturedPulses)
  {
    const uint16_t index = m_pulseCount++;
    m_pulses[index].durationUs =
        static_cast<uint16_t>(elapsedUs > UINT16_MAX ? UINT16_MAX : elapsedUs);
    m_pulses[index].level = m_lastLevel;
  }

  m_lastEdgeUs = nowUs;
  m_lastLevel = newLevel;
}

void SomfyRtsReceiver::startEdgeCapture()
{
  m_pulseCount = 0;
  m_lastLevel = GpioHal::readLevel(RadioDataPin);
  m_lastEdgeUs = micros();
  GpioHal::attachChangeInterrupt(RadioDataPin, handleDataEdgeInterrupt);
}

void SomfyRtsReceiver::resumeReception()
{
  if (m_receptionPaused)
  {
    m_receptionPaused = false;
    startEdgeCapture();
  }
}

bool SomfyRtsReceiver::configureRadio()
{
  uint8_t mismatchCount = 0;

  for (uint8_t address = 0; address < sizeof(Cmt2219aProfile); ++address)
  {
    const uint8_t expected = Cmt2219aProfile[address];
    m_spi.writeRegister(address, expected);
    const uint8_t actual = m_spi.readRegister(address);

    if (actual != expected)
    {
      Serial.printf("Mismatch at 0x%x\n", address);
      Serial.printf(" expected=0x%x\n", expected);
      Serial.printf(" actual=0x%x\n", actual);
      mismatchCount++;
    }
  }

  if (mismatchCount)
  {
    Serial.printf("Configuration mismatches: %d\n", mismatchCount);
    return false;
  }

  // Route demodulated DOUT to GPO4.
  const uint8_t gpoSelect = m_spi.readRegister(GpoSelectRegister);
  m_spi.writeRegister(GpoSelectRegister,
                      static_cast<uint8_t>(gpoSelect & ~Gpo4SelectMask));
  m_spi.writeRegister(ModeControlRegister, GoRxCommand);
  delay(ModeSwitchDelayMs);

  return true;
}

int16_t SomfyRtsReceiver::processCompletedCapture()
{
  Pulse capturedPulses[MaxCapturedPulses];
  uint16_t capturedCount;

  noInterrupts();
  if ((m_pulseCount == 0) || ((micros() - m_lastEdgeUs) <= CaptureIdleTimeoutUs))
  {
    interrupts();
    return NoButton;
  }

  capturedCount = m_pulseCount;
  GpioHal::detachChangeInterrupt(RadioDataPin);

  for (uint16_t i = 0; i < capturedCount; ++i)
  {
    capturedPulses[i].durationUs = m_pulses[i].durationUs;
    capturedPulses[i].level = m_pulses[i].level;
  }
  m_pulseCount = 0;
  m_receptionPaused = true;
  interrupts();

  if (capturedCount < MinPulsesToDecode)
  {
    resumeReception();
    return NoButton;
  }

  SomfyFrame frame;
  if (!decodeFrame(capturedPulses, capturedCount, frame))
  {
    resumeReception();
    return NoButton;
  }

  printFrame(frame);
  if (!isFromTargetRemote(frame))
  {
    resumeReception();
    return NoButton;
  }
  return frame.bytes[ButtonIdByte];
}

bool SomfyRtsReceiver::isPreambleDuration(uint32_t durationUs)
{
  return durationUs > PreambleMinUs && durationUs < PreambleMaxUs;
}

bool SomfyRtsReceiver::decodeFrame(const Pulse *pulses, uint16_t pulseCount,
                                   SomfyFrame &frame)
{
  for (uint16_t syncIndex = 1; syncIndex < pulseCount; ++syncIndex)
  {
    const uint32_t syncDurationUs = pulses[syncIndex].durationUs;
    if (syncDurationUs <= SoftwareSyncMinUs ||
        syncDurationUs >= SoftwareSyncMaxUs)
    {
      continue;
    }

    if (!isPreambleDuration(pulses[syncIndex - 1].durationUs))
    {
      continue;
    }

    uint8_t bits[FrameBitCount] = {};
    uint8_t bitCount = 0;
    uint8_t currentBit = 1;
    bool awaitingSecondHalfSymbol = false;
    bool timingValid = true;
    bool isFirstDataPulse = true;

    for (uint16_t i = syncIndex + 1;
         i < pulseCount && bitCount < FrameBitCount; ++i)
    {
      uint32_t durationUs = pulses[i].durationUs;
      if (isFirstDataPulse)
      {
        // The sync pulse ends mid-symbol; discard its trailing half symbol.
        durationUs = durationUs > HalfSymbolUs ? durationUs - HalfSymbolUs : 0;
        isFirstDataPulse = false;
      }
      if (durationUs <= GlitchMaxUs)
      {
        continue;
      }

      if (durationUs > 2 * HalfSymbolMinUs &&
          durationUs < 2 * HalfSymbolMaxUs)
      {
        currentBit = currentBit == 1 ? 0 : 1;
        bits[bitCount++] = currentBit;
      }
      else if (durationUs > HalfSymbolMinUs &&
               durationUs < HalfSymbolMaxUs)
      {
        if (awaitingSecondHalfSymbol)
        {
          awaitingSecondHalfSymbol = false;
        }
        else
        {
          awaitingSecondHalfSymbol = true;
          bits[bitCount++] = currentBit;
        }
      }
      else
      {
        timingValid = false;
        break;
      }
    }

    if (!timingValid || bitCount != FrameBitCount)
    {
      continue;
    }

    uint8_t obfuscatedBytes[FrameLength] = {};
    for (uint8_t bit = 0; bit < FrameBitCount; ++bit)
    {
      if (bits[bit] != 0)
      {
        obfuscatedBytes[bit / 8] |= static_cast<uint8_t>(0x80 >> (bit % 8));
      }
    }

    frame.bytes[KeyByte] = obfuscatedBytes[KeyByte];
    for (uint8_t i = 1; i < FrameLength; ++i)
    {
      frame.bytes[i] = obfuscatedBytes[i - 1] ^ obfuscatedBytes[i];
    }

    // Same checksum procedure and key handling as the MSP430 reference decoder.
    const uint8_t receivedChecksum = frame.bytes[ChecksumByte];
    frame.bytes[KeyByte] = ChecksumKey;
    frame.bytes[ChecksumByte] = 0;
    uint8_t computedChecksum = 0;
    for (uint8_t byte : frame.bytes)
    {
      computedChecksum ^= byte ^ (byte >> 4);
    }
    computedChecksum &= ChecksumMask;
    frame.bytes[KeyByte] = ChecksumKey + 1;
    frame.bytes[ChecksumByte] = receivedChecksum;
    frame.checksumValid =
        receivedChecksum ==
        static_cast<uint8_t>(ChecksumHighNibble | computedChecksum);
    return true;
  }
  return false;
}

void SomfyRtsReceiver::printFrame(const SomfyFrame &frame)
{
  Serial.printf("Decoded 80-bit frame: \n");
  Serial.printf("\tChecksum: %s\n", frame.checksumValid ? "valid" : "invalid");
  Serial.printf("\tCounter: 0x%02x%02x\n", frame.bytes[CounterHighByte],
                frame.bytes[CounterLowByte]);
  Serial.printf("\tButton ID: 0x%02x\n", frame.bytes[ButtonIdByte]);
  Serial.printf("\tRemote ID: 0x%x%x\n", frame.bytes[RemoteIdHighByte],
                frame.bytes[RemoteIdLowByte]);
  Serial.printf("\tConstant data: 0x%x%x%x\n", frame.bytes[ConstantDataByte0],
                frame.bytes[ConstantDataByte1], frame.bytes[ConstantDataByte2]);
}

bool SomfyRtsReceiver::isFromTargetRemote(const SomfyFrame &frame)
{
  return frame.bytes[RemoteIdHighByte] == TargetRemoteIdHigh &&
         frame.bytes[RemoteIdLowByte] == TargetRemoteIdLow;
}
