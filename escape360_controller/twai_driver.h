#pragma once

#include <Arduino.h>
#include <driver/twai.h>

#include "config.h"

struct TwaiHealth {
  bool installed;
  bool txEnabled;         // true = TWAI_MODE_NORMAL, false = TWAI_MODE_LISTEN_ONLY
  uint32_t rxFrames;
  uint32_t txFrames;
  uint32_t txErrors;
  uint32_t busErrors;
  uint32_t rxMissed;
  uint32_t busOffRecoveries;
  int driverState;        // twai_state_t
};

class TwaiDriver {
 public:
  bool begin(bool allowTx);
  void stop();
  bool reconfigureMode(bool allowTx);
  bool receive(twai_message_t& msg);
  bool transmit(const twai_message_t& msg);
  void pollHealth(uint32_t nowMs);
  void getHealth(TwaiHealth& out) const;

 private:
  TwaiHealth m_health = {};
  uint32_t m_lastHealthPollMs = 0;
};
