#pragma once

#include <cstdint>

#include "spi_hal.h"

class SomfyRtsReceiver
{
public:
  static constexpr int16_t NoButton = -1;

  SomfyRtsReceiver();

  bool begin();
  // Returns the button ID of a frame from the target remote, or NoButton.
  int16_t pollForButtonId();
  void resumeReception();

  unsigned getRssi();

private:
  enum
  {
    MaxCapturedPulses = 512,
    FrameLength = 10,
    FrameBitCount = FrameLength * 8
  };

  struct Pulse
  {
    uint16_t durationUs;
    bool level;
  };

  struct SomfyFrame
  {
    uint8_t bytes[FrameLength];
    bool checksumValid;
  };

  static SomfyRtsReceiver *s_activeReceiver;

  volatile Pulse m_pulses[MaxCapturedPulses];
  volatile uint16_t m_pulseCount;
  volatile uint32_t m_lastEdgeUs;
  volatile bool m_lastLevel;
  bool m_receptionPaused;
  SpiHal m_spi;

  static void handleDataEdgeInterrupt();
  void recordEdge();
  void startEdgeCapture();
  bool configureRadio();
  int16_t processCompletedCapture();
  static bool isPreambleDuration(uint32_t durationUs);
  static bool decodeFrame(const Pulse *pulses, uint16_t pulseCount,
                          SomfyFrame &frame);
  static void printFrame(const SomfyFrame &frame);
  static bool isFromTargetRemote(const SomfyFrame &frame);
};
