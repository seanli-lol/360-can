#pragma once

#include <Arduino.h>

#include "can_protocol.h"
#include "config.h"
#include "twai_driver.h"

enum ComfortBlinkState : uint8_t {
  CBF_IDLE      = 0,
  CBF_TRACKING  = 1,  // 正在跟踪原车轻拨
  CBF_EXTENDING = 2,  // 正在补发额外 2 次同侧闪烁
  CBF_COOLDOWN  = 3,  // 自触发冷却锁（防止补发帧再次触发死循环）
};

struct ComfortBlinkStatus {
  ComfortBlinkState state;
  TurnDirection trackedDir;
  uint32_t extendCount;
  uint16_t cooldownRemainMs;
};

class ComfortBlinkController {
 public:
  void init();
  void update(uint32_t nowMs, const AppConfig& cfg, const VehicleState& veh, TwaiDriver& twai);
  void getStatus(ComfortBlinkStatus& out) const;
  static const char* stateToString(ComfortBlinkState s);

 private:
  ComfortBlinkStatus m_status = {};
  uint32_t m_trackStartMs     = 0;
  uint32_t m_extendStartMs    = 0;
  uint32_t m_cooldownStartMs  = 0;
  uint32_t m_lastTxMs         = 0;
  uint8_t m_peakBlinkCount    = 0;
  TurnDirection m_prevTurnDir = TURN_OFF;
};
