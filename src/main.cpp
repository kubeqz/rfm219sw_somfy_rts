#include <Arduino.h>
#include <SPI.h>

#include "rf_profile.h"

namespace
{
  constexpr uint8_t kSpiSckPin = 2;
  constexpr uint8_t kSpiMisoPin = 4;
  constexpr uint8_t kSpiMosiPin = 3;
  constexpr uint8_t kRadioCsPin = 5;
  constexpr uint8_t kRadioDataPin = 6;
  constexpr uint8_t kRadioFcsbPin = 7;
  constexpr uint8_t kRegisterCount = 62;
  constexpr uint16_t kPulseCapacity = 512;
  constexpr uint32_t kFrameQuietUs = 12000;
  constexpr uint8_t kSomfyMessageLength = 10;
  constexpr uint8_t kSomfyBitCount = kSomfyMessageLength * 8;
  constexpr uint32_t kPulseTimeMinUs = 500;
  constexpr uint32_t kPulseTimeMaxUs = 800;
  constexpr uint32_t kPulseTimeUs = 650;
  constexpr uint32_t kPreambleMinUs = 2400;
  constexpr uint32_t kPreambleMaxUs = 2700;
  constexpr uint32_t kSyncMinUs = 4700;
  constexpr uint32_t kSyncMaxUs = 5000;

  struct Pulse
  {
    uint16_t durationUs;
    uint8_t level;
  };

  struct DecodedFrame
  {
    uint8_t bytes[kSomfyMessageLength];
    bool checksumValid;
  };

  volatile Pulse g_pulses[kPulseCapacity];
  volatile uint16_t g_pulseCount = 0;
  volatile uint32_t g_lastEdgeUs = 0;
  volatile uint8_t g_lastLevel = LOW;
  volatile bool g_captureOverflow = false;
  bool g_radioReady = false;

  void onRadioDataEdge()
  {
    const uint32_t now = micros();
    const uint32_t elapsed = now - g_lastEdgeUs;
    const uint8_t currentLevel = digitalRead(kRadioDataPin);

    if (g_pulseCount < kPulseCapacity)
    {
      const uint16_t index = g_pulseCount++;
      g_pulses[index].durationUs =
          static_cast<uint16_t>(elapsed > UINT16_MAX ? UINT16_MAX : elapsed);
      g_pulses[index].level = g_lastLevel;
    }
    else
    {
      g_captureOverflow = true;
    }

    g_lastEdgeUs = now;
    g_lastLevel = currentLevel;
  }

  void writeRegister(uint8_t address, uint8_t value)
  {
    digitalWrite(kRadioCsPin, LOW);
    delayMicroseconds(5);
    SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE0));
    SPI.transfer(address & 0x7F);
    SPI.transfer(value);
    delayMicroseconds(5);
    SPI.endTransaction();
    digitalWrite(kRadioCsPin, HIGH);
    delayMicroseconds(5);
  }

  uint8_t readRegister(uint8_t address)
  {
    digitalWrite(kRadioCsPin, LOW);
    delayMicroseconds(5);
    SPI.beginTransaction(SPISettings(200000, MSBFIRST, SPI_MODE0));
    SPI.transfer(0x80 | (address & 0x7F));
    const uint8_t value = SPI.transfer(0x00);
    delayMicroseconds(5);
    SPI.endTransaction();
    digitalWrite(kRadioCsPin, HIGH);
    delayMicroseconds(5);
    return value;
  }

  void configureRadio()
  {
    uint8_t errors = 0;

    for (uint8_t address = 0;
         address < kRegisterCount;
         ++address)
    {

      uint8_t expected = kCmt2219aProfile[address];

      writeRegister(address, expected);

      uint8_t actual = readRegister(address);

      if (actual != expected)
      {
        Serial.print("Mismatch at 0x");
        Serial.print(address, HEX);

        Serial.print(" expected=0x");
        Serial.print(expected, HEX);

        Serial.print(" actual=0x");
        Serial.println(actual, HEX);

        errors++;
      }
    }

    Serial.print("Configuration mismatches: ");
    Serial.println(errors);

    // Select DOUT on GPO4
    uint8_t io = readRegister(0x40);
    writeRegister(0x40, io & 0x3F);

    // Request RX mode
    writeRegister(0x47, 0x08);

    delay(10);

    uint8_t state = readRegister(0x47);

    Serial.print("Operating state: 0x");
    Serial.println(state, HEX);

    g_radioReady = ((state & 0xE0) == 0x80);
  }

  bool isPreamblePulse(uint32_t duration)
  {
    return duration > kPreambleMinUs && duration < kPreambleMaxUs;
  }

  bool decodeSomfyFrame(const Pulse *pulses, uint16_t count,
                        DecodedFrame &frame)
  {
    for (uint16_t syncIndex = 1; syncIndex < count; ++syncIndex)
    {
      const uint32_t syncDuration = pulses[syncIndex].durationUs;
      if (syncDuration <= kSyncMinUs || syncDuration >= kSyncMaxUs)
      {
        continue;
      }

      bool hasPreamble = false;
      for (uint16_t i = syncIndex;
           i > 0 && isPreamblePulse(pulses[i - 1].durationUs); --i)
      {
        hasPreamble = true;
      }
      if (!hasPreamble)
      {
        continue;
      }

      uint8_t bits[kSomfyBitCount] = {};
      uint8_t bitCount = 0;
      uint8_t lastBit = 1;
      bool waitingForSecondShortPulse = false;
      bool timingValid = true;
      bool applySyncShift = true;

      for (uint16_t i = syncIndex + 1;
           i < count && bitCount < kSomfyBitCount; ++i)
      {
        uint32_t duration = pulses[i].durationUs;
        if (applySyncShift)
        {
          duration = duration > kPulseTimeUs ? duration - kPulseTimeUs : 0;
          applySyncShift = false;
        }
        if (duration <= 100)
        {
          continue;
        }

        if (duration > 2 * kPulseTimeMinUs &&
            duration < 2 * kPulseTimeMaxUs)
        {
          lastBit = lastBit == 1 ? 0 : 1;
          bits[bitCount++] = lastBit;
        }
        else if (duration > kPulseTimeMinUs &&
                 duration < kPulseTimeMaxUs)
        {
          if (waitingForSecondShortPulse)
          {
            waitingForSecondShortPulse = false;
          }
          else
          {
            waitingForSecondShortPulse = true;
            bits[bitCount++] = lastBit;
          }
        }
        else
        {
          timingValid = false;
          break;
        }
      }

      if (!timingValid || bitCount != kSomfyBitCount)
      {
        continue;
      }

      uint8_t received[kSomfyMessageLength] = {};
      for (uint8_t bit = 0; bit < kSomfyBitCount; ++bit)
      {
        if (bits[bit] != 0)
        {
          received[bit / 8] |= static_cast<uint8_t>(0x80 >> (bit % 8));
        }
      }

      frame.bytes[0] = received[0];
      for (uint8_t i = 1; i < kSomfyMessageLength; ++i)
      {
        frame.bytes[i] = received[i - 1] ^ received[i];
      }

      const uint8_t receivedChecksum = frame.bytes[1];
      frame.bytes[0] = 0xA3;
      frame.bytes[1] = 0;
      uint8_t checksum = 0;
      for (uint8_t byte : frame.bytes)
      {
        checksum ^= byte ^ (byte >> 4);
      }
      checksum &= 0x0F;
      frame.bytes[0] = 0xA4;
      frame.bytes[1] = receivedChecksum;
      frame.checksumValid = (receivedChecksum == static_cast<uint8_t>(0xF0 | checksum));
      return true;
    }
    return false;
  }

  void printHexByte(uint8_t value)
  {
    if (value < 0x10)
    {
      Serial.print('0');
    }
    Serial.print(value, HEX);
  }

  void printCapture(const Pulse *pulses, uint16_t count, bool overflow)
  {
    if (count < 4)
    {
      return;
    }

    Serial.print("RF capture: ");
    Serial.print(count);
    Serial.print(" pulse intervals");
    if (overflow)
    {
      Serial.print(" (truncated)");
    }
    Serial.println();

    DecodedFrame frame;
    if (decodeSomfyFrame(pulses, count, frame))
    {
      Serial.print("Decoded 80-bit frame: ");
      Serial.println();
      Serial.print("Checksum: ");
      Serial.println(frame.checksumValid ? "valid" : "invalid");
      Serial.print("Counter: 0x");
      printHexByte(frame.bytes[2]);
      printHexByte(frame.bytes[3]);
      Serial.println();
      Serial.print("Button ID: 0x");
      printHexByte(frame.bytes[4]);
      Serial.println();
      Serial.print("Remote ID: 0x");
      printHexByte(frame.bytes[5]);
      printHexByte(frame.bytes[6]);
      Serial.println();
      Serial.print("Constant data: 0x");
      printHexByte(frame.bytes[7]);
      printHexByte(frame.bytes[8]);
      printHexByte(frame.bytes[9]);
      Serial.println();
    }
    else
    {
      Serial.println("No complete 80-bit frame found.");
    }
  }

  void processCapture()
  {
    Pulse localPulses[kPulseCapacity];
    uint16_t count;
    bool overflow;

    noInterrupts();
    if (g_pulseCount == 0 || micros() - g_lastEdgeUs <= kFrameQuietUs)
    {
      interrupts();
      return;
    }
    count = g_pulseCount;
    overflow = g_captureOverflow;
    for (uint16_t i = 0; i < count; ++i)
    {
      localPulses[i].durationUs = g_pulses[i].durationUs;
      localPulses[i].level = g_pulses[i].level;
    }
    g_pulseCount = 0;
    g_captureOverflow = false;
    interrupts();

    printCapture(localPulses, count, overflow);
  }

} // namespace

void setup()
{
  Serial.begin(115200);

  Serial.println("\nRFM219SW / CMT2219A Somfy RTS receive monitor");
  Serial.println("Receive only; no transmit or replay functionality.");

  pinMode(kRadioFcsbPin, OUTPUT);
  digitalWrite(kRadioFcsbPin, HIGH);
  pinMode(kRadioCsPin, OUTPUT);
  digitalWrite(kRadioCsPin, HIGH);
  SPI.setSCK(kSpiSckPin);
  SPI.setRX(kSpiMisoPin);
  SPI.setTX(kSpiMosiPin);
  SPI.setCS(kRadioCsPin);
  SPI.begin();
  configureRadio();

  if (!g_radioReady)
  {
    return;
  }

  pinMode(kRadioDataPin, INPUT);
  g_lastLevel = digitalRead(kRadioDataPin);
  g_lastEdgeUs = micros();
  attachInterrupt(digitalPinToInterrupt(kRadioDataPin), onRadioDataEdge, CHANGE);
}

void loop()
{
  if (!g_radioReady)
  {
    delay(1000);
    return;
  }

  if (g_pulseCount > 0)
  {
    processCapture();
  }
  delay(1);
}