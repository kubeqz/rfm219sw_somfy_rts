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

  constexpr uint32_t GlitchMaxUs = 100;
  // Nominal Somfy timings are 640 us half symbols, 2560 us hardware sync and
  // 4850 us software sync. The demodulator shortens highs and stretches lows
  // by roughly 100 us each, so the windows are asymmetric around nominal.
  constexpr uint32_t ShortPulseMinUs = 400;
  constexpr uint32_t ShortPulseMaxUs = 960;
  constexpr uint32_t LongPulseMinUs = 960;
  constexpr uint32_t LongPulseMaxUs = 1700;
  constexpr uint32_t PreambleMinUs = 2200;
  constexpr uint32_t PreambleMaxUs = 2900;
  // First frames carry two hardware sync symbols (four pulses), repeats seven.
  constexpr uint8_t MinPreamblePulses = 4;
  constexpr uint32_t SoftwareSyncMinUs = 4000;
  constexpr uint32_t SoftwareSyncMaxUs = 5500;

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

  bool isPreambleDuration(uint32_t durationUs)
  {
    return durationUs > PreambleMinUs && durationUs < PreambleMaxUs;
  }

  bool isSoftwareSyncDuration(uint32_t durationUs)
  {
    return durationUs > SoftwareSyncMinUs && durationUs < SoftwareSyncMaxUs;
  }

  // Returns how many Manchester half symbols a pulse spans, or 0 if invalid.
  uint8_t halfSymbolsInPulse(uint32_t durationUs)
  {
    if (durationUs > ShortPulseMinUs && durationUs < ShortPulseMaxUs)
    {
      return 1;
    }
    if (durationUs >= LongPulseMinUs && durationUs < LongPulseMaxUs)
    {
      return 2;
    }
    return 0;
  }
}

SomfyRtsReceiver *SomfyRtsReceiver::s_activeReceiver = nullptr;

SomfyRtsReceiver::SomfyRtsReceiver()
    : m_stage(DetectionStage::Preamble), m_frameBytes{}, m_lastEdgeUs(0),
      m_lastLevel(false), m_pendingDurationUs(0), m_pendingLevel(false),
      m_hasPendingPulse(false), m_preamblePulseCount(0), m_halfSymbolCount(0),
      m_firstHalfLevel(false), m_receptionPaused(false)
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

  noInterrupts();
  flushSettledPulse();
  interrupts();

  if (m_stage != DetectionStage::FrameReady)
  {
    return NoButton;
  }

  // The ISR leaves the frame untouched until detection restarts.
  uint8_t obfuscatedBytes[FrameLength];
  for (uint8_t i = 0; i < FrameLength; ++i)
  {
    obfuscatedBytes[i] = m_frameBytes[i];
  }

  SomfyFrame frame;
  decodeFrame(obfuscatedBytes, frame);
  printFrame(frame);

  if (!frame.checksumValid || !isFromTargetRemote(frame))
  {
    restartDetection();
    return NoButton;
  }

  m_receptionPaused = true;
  return frame.bytes[ButtonIdByte];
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
  const bool newLevel = GpioHal::readLevel(RadioDataPin);
  if (newLevel == m_lastLevel)
  {
    // Both edges of a spike were serviced by one interrupt.
    return;
  }

  const uint32_t durationUs = nowUs - m_lastEdgeUs;
  const bool pulseLevel = m_lastLevel;
  m_lastEdgeUs = nowUs;
  m_lastLevel = newLevel;

  // Pulses are held back by one edge so that a spike and the pulse after it
  // can be folded into the pulse that the spike interrupted.
  if (durationUs <= GlitchMaxUs)
  {
    if (m_hasPendingPulse)
    {
      m_pendingDurationUs += durationUs;
    }
    return;
  }

  if (m_hasPendingPulse && pulseLevel == m_pendingLevel)
  {
    m_pendingDurationUs += durationUs;
    return;
  }

  if (m_hasPendingPulse)
  {
    processPulse(m_pendingDurationUs, m_pendingLevel);
  }
  m_pendingDurationUs = durationUs;
  m_pendingLevel = pulseLevel;
  m_hasPendingPulse = true;
}

// Must run with interrupts disabled. Releases the held-back pulse once the
// line has kept the opposite level longer than a spike, so the pulse can no
// longer grow. Without this, a frame ending low would wait for the next edge.
void SomfyRtsReceiver::flushSettledPulse()
{
  if (m_hasPendingPulse && m_lastLevel != m_pendingLevel &&
      micros() - m_lastEdgeUs > GlitchMaxUs)
  {
    m_hasPendingPulse = false;
    processPulse(m_pendingDurationUs, m_pendingLevel);
  }
}

void SomfyRtsReceiver::processPulse(uint32_t durationUs, bool level)
{
  switch (m_stage)
  {
  case DetectionStage::Preamble:
    detectPreamble(durationUs);
    break;
  case DetectionStage::SoftwareSync:
    detectSoftwareSync(durationUs, level);
    break;
  case DetectionStage::Payload:
    detectPayload(durationUs, level);
    break;
  case DetectionStage::FrameReady:
    break;
  }
}

void SomfyRtsReceiver::startEdgeCapture()
{
  m_lastLevel = GpioHal::readLevel(RadioDataPin);
  m_lastEdgeUs = micros();
  GpioHal::attachChangeInterrupt(RadioDataPin, handleDataEdgeInterrupt);
}

void SomfyRtsReceiver::restartDetection()
{
  noInterrupts();
  resetToPreamble();
  interrupts();
}

void SomfyRtsReceiver::resetToPreamble()
{
  m_preamblePulseCount = 0;
  m_stage = DetectionStage::Preamble;
}

void SomfyRtsReceiver::detectPreamble(uint32_t durationUs)
{
  if (!isPreambleDuration(durationUs))
  {
    m_preamblePulseCount = 0;
    return;
  }

  if (++m_preamblePulseCount >= MinPreamblePulses)
  {
    m_stage = DetectionStage::SoftwareSync;
  }
}

void SomfyRtsReceiver::detectSoftwareSync(uint32_t durationUs, bool level)
{
  if (isPreambleDuration(durationUs))
  {
    return;
  }

  if (!level || !isSoftwareSyncDuration(durationUs))
  {
    resetToPreamble();
    return;
  }

  for (uint8_t i = 0; i < FrameLength; ++i)
  {
    m_frameBytes[i] = 0;
  }
  m_halfSymbolCount = 0;
  m_stage = DetectionStage::Payload;
}

void SomfyRtsReceiver::detectPayload(uint32_t durationUs, bool level)
{
  const uint8_t halfSymbols = halfSymbolsInPulse(durationUs);
  bool valid = halfSymbols != 0;

  for (uint8_t i = 0;
       valid && i < halfSymbols && m_stage == DetectionStage::Payload; ++i)
  {
    valid = processHalfSymbol(level);
  }

  if (!valid)
  {
    resetToPreamble();
    detectPreamble(durationUs);
  }
}

bool SomfyRtsReceiver::processHalfSymbol(bool level)
{
  // The first half symbol is the low gap that follows the software sync.
  if (m_halfSymbolCount == 0)
  {
    m_halfSymbolCount = 1;
    return !level;
  }

  const uint8_t position = m_halfSymbolCount - 1;
  const uint8_t bitIndex = position / 2;
  m_halfSymbolCount++;

  if (position % 2 != 0)
  {
    // Manchester requires a transition in the middle of every symbol.
    return level != m_firstHalfLevel;
  }

  // A low-to-high symbol encodes 1, so the first half alone gives the bit.
  // This also covers the last bit, whose low second half can merge into the
  // inter-frame gap and never end with an edge.
  m_firstHalfLevel = level;
  if (!level)
  {
    const uint8_t byteIndex = bitIndex / 8;
    m_frameBytes[byteIndex] = static_cast<uint8_t>(
        m_frameBytes[byteIndex] | (0x80 >> (bitIndex % 8)));
  }

  if (bitIndex + 1 == FrameBitCount)
  {
    m_stage = DetectionStage::FrameReady;
  }
  return true;
}

void SomfyRtsReceiver::resumeReception()
{
  if (m_receptionPaused)
  {
    m_receptionPaused = false;
    restartDetection();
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

void SomfyRtsReceiver::decodeFrame(const uint8_t *obfuscatedBytes,
                                   SomfyFrame &frame)
{
  frame.bytes[KeyByte] = obfuscatedBytes[KeyByte];
  for (uint8_t i = 1; i < FrameLength; ++i)
  {
    frame.bytes[i] = obfuscatedBytes[i - 1] ^ obfuscatedBytes[i];
  }

  // Same checksum procedure as the MSP430 reference decoder.
  const uint8_t receivedKey = frame.bytes[KeyByte];
  const uint8_t receivedChecksum = frame.bytes[ChecksumByte];
  frame.bytes[KeyByte] = ChecksumKey;
  frame.bytes[ChecksumByte] = 0;
  uint8_t computedChecksum = 0;
  for (uint8_t byte : frame.bytes)
  {
    computedChecksum ^= byte ^ (byte >> 4);
  }
  computedChecksum &= ChecksumMask;
  frame.bytes[KeyByte] = receivedKey;
  frame.bytes[ChecksumByte] = receivedChecksum;
  frame.checksumValid =
      receivedChecksum ==
      static_cast<uint8_t>(ChecksumHighNibble | computedChecksum);
}

void SomfyRtsReceiver::printFrame(const SomfyFrame &frame)
{
  Serial.printf("Decoded 80-bit frame: \n");
  Serial.printf("\tChecksum: %s\n", frame.checksumValid ? "valid" : "invalid");
  Serial.printf("\tCounter: 0x%02x%02x\n", frame.bytes[CounterHighByte],
                frame.bytes[CounterLowByte]);
  Serial.printf("\tButton ID: 0x%02x\n", frame.bytes[ButtonIdByte]);
  Serial.printf("\tRemote ID: 0x%02x%02x\n", frame.bytes[RemoteIdHighByte],
                frame.bytes[RemoteIdLowByte]);
  Serial.printf("\tConstant data: 0x%02x%02x%02x\n",
                frame.bytes[ConstantDataByte0], frame.bytes[ConstantDataByte1],
                frame.bytes[ConstantDataByte2]);
}

bool SomfyRtsReceiver::isFromTargetRemote(const SomfyFrame &frame)
{
  return frame.bytes[RemoteIdHighByte] == TargetRemoteIdHigh &&
         frame.bytes[RemoteIdLowByte] == TargetRemoteIdLow;
}
