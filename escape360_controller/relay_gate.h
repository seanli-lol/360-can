#pragma once

#include <Arduino.h>

#include "can_protocol.h"
#include "config.h"

struct RelayGateStatus {
  bool blocked;                 // false=LOW(释放/COM-NC导通/放行360), true=HIGH(吸合/COM-NC断开/屏蔽360)
  RelayOverrideMode overrideMode;
  bool highSpeedLatched;        // 车速滞回状态（true 表示当前处于高速段）
  bool hardTurnDetected;        // 是否已确认为重拨拐弯
  uint32_t lastSwitchMs;
  uint32_t switchCount;
  char reason[48];              // 当前决策原因（用于 Web 看板展示）
};

class RelayGateController {
 public:
  void init();
  void setOverride(RelayOverrideMode mode);
  void update(uint32_t nowMs, const AppConfig& cfg, const VehicleState& veh);
  void getStatus(RelayGateStatus& out) const;

 private:
  void applyHardware(bool wantBlocked, bool urgentFailSafe, uint32_t nowMs, uint16_t minHoldMs, const char* reason);
  void updateSpeedHysteresis(const AppConfig& cfg, const VehicleState& veh);

  RelayGateStatus m_status   = {};
  uint32_t m_lastSpeedSeq    = 0;
  uint8_t m_aboveBlockCnt    = 0;
  uint8_t m_belowAllowCnt    = 0;
  uint32_t m_lastHardTurnMs  = 0;  // 最近一次确认重闪的时刻（用于回正后尾延放行）
};
