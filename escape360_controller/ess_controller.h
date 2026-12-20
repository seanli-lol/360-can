#pragma once

#include <Arduino.h>

#include "can_protocol.h"
#include "config.h"
#include "twai_driver.h"

enum EssState : uint8_t {
  ESS_IDLE     = 0,
  ESS_ARMED    = 1,
  ESS_ACTIVE   = 2,
  ESS_HOLDING  = 3,
};

struct EssStatus {
  EssState state;
  float decelMs2;         // 当前滑动窗口减速度（正值表示正在减速，单位 m/s²）
  uint32_t triggerCount;
  bool txCommanded;       // 是否实际通过 CAN 发送了双闪指令
};

class EssController {
 public:
  void init();
  void update(uint32_t nowMs, const AppConfig& cfg, const VehicleState& veh, TwaiDriver& twai);
  void getStatus(EssStatus& out) const;
  static const char* stateToString(EssState s);

 private:
  struct SpeedSample {
    uint32_t tsMs;
    float speedKmh;
  };

  static constexpr uint8_t WINDOW_SIZE = 16;
  SpeedSample m_ring[WINDOW_SIZE]      = {};
  uint8_t m_ringHead                   = 0;
  uint8_t m_ringCount                  = 0;
  uint32_t m_lastSampleMs              = 0;

  EssStatus m_status          = {};
  uint32_t m_highDecelStartMs = 0;
  uint32_t m_holdStartMs      = 0;
  uint32_t m_lastTxMs         = 0;

  void pushSpeedSample(uint32_t nowMs, float speedKmh);
  float computeDecelMs2(uint32_t nowMs) const;
  void sendHazardFrameIfPermitted(bool enable, uint32_t nowMs, const AppConfig& cfg, TwaiDriver& twai);
};
