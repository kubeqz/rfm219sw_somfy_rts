#include <Arduino.h>

#include "gpio_hal.h"
#include "somfy_rts_receiver.h"

namespace
{
  constexpr uint32_t SerialBaudRate = 115200;
  constexpr uint8_t TriggerOutputPin = 8;
  constexpr uint32_t TriggerPulseDurationMs = 100;
  constexpr uint8_t TargetButtonId = 0xE0;

  SomfyRtsReceiver g_somfyReceiver;
  bool g_triggerPulseActive = false;
  uint32_t g_triggerPulseStartMs = 0;
}

void setup()
{
  Serial.begin(SerialBaudRate);
  delay(1000);

  Serial.printf("CMT2219A Somfy RTS receive monitor\n");

  GpioHal::configureOutput(TriggerOutputPin, false);

  if (!g_somfyReceiver.begin())
  {
    Serial.printf("Radio configuration failed; check wiring.\n");
    while (true)
    {
      delay(1000);
    }
  }
}

void loop()
{
  static uint32_t rssiReadCounter = 0;
  const int16_t buttonId = g_somfyReceiver.pollForButtonId();

  rssiReadCounter++;
  if (rssiReadCounter >= 1000) {
    rssiReadCounter = 0;

    const uint8_t rssi = g_somfyReceiver.getRssi();
    Serial.printf("RSSI: %d\n", rssi);
  }

  if (buttonId != SomfyRtsReceiver::NoButton)
  {
    if (!g_triggerPulseActive)
    {
      Serial.printf("Trigger pulse started.\n");

      GpioHal::writeLevel(TriggerOutputPin, true);
      g_triggerPulseActive = true;
      g_triggerPulseStartMs = millis();
    }
  }

  if (g_triggerPulseActive &&
      millis() - g_triggerPulseStartMs >= TriggerPulseDurationMs)
  {
    GpioHal::writeLevel(TriggerOutputPin, false);
    g_triggerPulseActive = false;
    g_somfyReceiver.resumeReception();

    Serial.printf("Trigger pulse completed.\n");
  }

  delay(1);
}
