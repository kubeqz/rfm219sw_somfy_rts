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
    FrameLength = 10,
    FrameBitCount = FrameLength * 8
  };

  enum class DetectionStage : uint8_t
  {
    Preamble,
    SoftwareSync,
    Payload,
    FrameReady
  };

  struct SomfyFrame
  {
    uint8_t bytes[FrameLength];
    bool checksumValid;
  };

  static SomfyRtsReceiver *s_activeReceiver;

  volatile DetectionStage m_stage;
  volatile uint8_t m_frameBytes[FrameLength];
  uint32_t m_lastEdgeUs;
  bool m_lastLevel;
  uint32_t m_pendingDurationUs;
  bool m_pendingLevel;
  bool m_hasPendingPulse;
  uint8_t m_preamblePulseCount;
  uint8_t m_halfSymbolCount;
  bool m_firstHalfLevel;
  bool m_receptionPaused;
  SpiHal m_spi;

  static void handleDataEdgeInterrupt();
  void recordEdge();
  void flushSettledPulse();
  void processPulse(uint32_t durationUs, bool level);
  void startEdgeCapture();
  void restartDetection();
  void resetToPreamble();
  void detectPreamble(uint32_t durationUs);
  void detectSoftwareSync(uint32_t durationUs, bool level);
  void detectPayload(uint32_t durationUs, bool level);
  bool processHalfSymbol(bool level);
  bool configureRadio();
  static void decodeFrame(const uint8_t *obfuscatedBytes, SomfyFrame &frame);
  static void printFrame(const SomfyFrame &frame);
  static bool isFromTargetRemote(const SomfyFrame &frame);
};
