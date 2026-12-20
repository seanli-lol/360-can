#include "relay_gate.h"

#include <cstring>

void RelayGateController::init() {
  memset(&m_status, 0, sizeof(m_status));
  // 失效安全：上电立刻输出 LOW -> 继电器释放 -> COM-NC 导通 -> 放行原车 360
  digitalWrite(Pins::RELAY, LOW);
  pinMode(Pins::RELAY, OUTPUT);

  m_status.blocked      = false;
  m_status.overrideMode = RELAY_OVERRIDE_AUTO;
  strncpy(m_status.reason, "上电失效安全默认放行", sizeof(m_status.reason) - 1);
}

void RelayGateController::setOverride(RelayOverrideMode mode) {
  m_status.overrideMode = mode;
}

void RelayGateController::updateSpeedHysteresis(const AppConfig& cfg, const VehicleState& veh) {
  if (!veh.speedValid) {
    m_status.highSpeedLatched = false;
    m_aboveBlockCnt           = 0;
    m_belowAllowCnt           = 0;
    return;
  }

  // 仅在收到新一帧车速时累计防抖帧数
  if (veh.speedFrameSeq == m_lastSpeedSeq) {
    return;
  }
  m_lastSpeedSeq = veh.speedFrameSeq;

  if (!m_status.highSpeedLatched) {
    if (veh.speedKmh >= cfg.speedBlockKmh) {
      if (m_aboveBlockCnt < 255) m_aboveBlockCnt++;
      m_belowAllowCnt = 0;
      if (m_aboveBlockCnt >= cfg.speedDebounceCount) {
        m_status.highSpeedLatched = true;
        m_aboveBlockCnt           = 0;
      }
    } else {
      m_aboveBlockCnt = 0;
    }
  } else {
    if (veh.speedKmh <= cfg.speedAllowKmh) {
      if (m_belowAllowCnt < 255) m_belowAllowCnt++;
      m_aboveBlockCnt = 0;
      if (m_belowAllowCnt >= cfg.speedDebounceCount) {
        m_status.highSpeedLatched = false;
        m_belowAllowCnt           = 0;
      }
    } else {
      m_belowAllowCnt = 0;
    }
  }
}

void RelayGateController::applyHardware(bool wantBlocked,
                                        bool urgentFailSafe,
                                        uint32_t nowMs,
                                        uint16_t minHoldMs,
                                        const char* reason) {
  strncpy(m_status.reason, reason, sizeof(m_status.reason) - 1);
  m_status.reason[sizeof(m_status.reason) - 1] = '\0';

  if (wantBlocked == m_status.blocked) {
    return;
  }

  // 最小保持时间防机械继电器频繁抖动（紧急兜底放行除外，如挂 R 挡或 CAN 超时立即放行）
  if (!urgentFailSafe && (nowMs - m_status.lastSwitchMs < minHoldMs)) {
    return;
  }

  m_status.blocked      = wantBlocked;
  m_status.lastSwitchMs = nowMs;
  m_status.switchCount++;
  digitalWrite(Pins::RELAY, m_status.blocked ? HIGH : LOW);

  Serial.printf("[RELAY] %s | 原因: %s\n",
                m_status.blocked ? "吸合(COM-NC断开/屏蔽360)" : "释放(COM-NC导通/放行360)",
                m_status.reason);
}

void RelayGateController::update(uint32_t nowMs, const AppConfig& cfg, const VehicleState& veh) {
  // 1. 网页手动调试覆盖（最高优先级）
  if (m_status.overrideMode == RELAY_OVERRIDE_ALLOW) {
    applyHardware(false, true, nowMs, cfg.relayMinHoldMs, "手动强制放行");
    return;
  }
  if (m_status.overrideMode == RELAY_OVERRIDE_BLOCK) {
    applyHardware(true, true, nowMs, cfg.relayMinHoldMs, "手动强制屏蔽");
    return;
  }

  // 2. 总开关关闭 -> 失效安全放行
  if (!cfg.relayMasterEnable) {
    applyHardware(false, true, nowMs, cfg.relayMinHoldMs, "门控总开关已关闭(放行)");
    return;
  }

  // 3. CAN 失联兜底 -> 立即放行恢复原车状态
  if (!veh.canOnline) {
    m_status.highSpeedLatched = false;
    m_status.hardTurnDetected = false;
    applyHardware(false, true, nowMs, cfg.relayMinHoldMs, "CAN离线兜底放行");
    return;
  }

  // 4. 挂 R 挡 -> 立即放行（双保险，确保倒车影像绝对不受任何影响）
  if (veh.gear == GEAR_R || veh.reverseFlag202) {
    applyHardware(false, true, nowMs, cfg.relayMinHoldMs, "R挡倒车优先放行");
    return;
  }

  // 更新车速滞回与防抖状态
  updateSpeedHysteresis(cfg, veh);

  // 判定是否为重拨转向灯（重闪拐弯）：
  // 1. 稳妥主判定：单侧闪烁次数达到 hardTurnMinBlinks(默认4下，轻闪正好3下绝不误触发)
  //    或连续持续超过 hardTurnConfirmMs(默认2450ms)
  // 2. 可选极速判定（实验性）：若用户开启 fastHardTurnBy38A，且起手瞬间 0x38A B2 == 0xD0
  bool isSingleTurn = (veh.turnDir == TURN_LEFT || veh.turnDir == TURN_RIGHT);
  bool hardByCountOrTime =
      isSingleTurn &&
      ((veh.turnBlinkCount >= cfg.hardTurnMinBlinks) || (veh.turnActiveDurationMs >= cfg.hardTurnConfirmMs));
  bool hardBy38A = isSingleTurn && cfg.fastHardTurnBy38A && (veh.body38AByte2AtStart == 0xD0);

  m_status.hardTurnDetected = hardByCountOrTime || hardBy38A;
  if (m_status.hardTurnDetected) {
    m_lastHardTurnMs = nowMs;
  }

  // 重闪刚结束时的优雅退出尾延（让 360 画面自然关闭，不抢断）
  bool inReleaseTail =
      (!isSingleTurn) && (m_lastHardTurnMs > 0) && (nowMs - m_lastHardTurnMs < cfg.turnReleaseHoldMs);

  // 5. 双闪期间屏蔽 360（防止紧急双闪挡住导航）
  if (cfg.blockOnHazard && (veh.hazardSwitchOn || veh.turnDir == TURN_HAZARD)) {
    m_lastHardTurnMs = 0;
    applyHardware(true, false, nowMs, cfg.relayMinHoldMs, "双闪期间屏蔽360");
    return;
  }

  // 6. 策略分支
  if (cfg.blinkPolicy == BLINK_POLICY_SPEED_ONLY) {
    if (!veh.speedValid) {
      applyHardware(false, false, nowMs, cfg.relayMinHoldMs, "车速未标定(默认放行)");
      return;
    }
    if (m_status.highSpeedLatched) {
      applyHardware(true, false, nowMs, cfg.relayMinHoldMs, "高速车速门控屏蔽");
    } else {
      applyHardware(false, false, nowMs, cfg.relayMinHoldMs, "低速车速门控放行");
    }
    return;
  }

  // BLINK_POLICY_BLOCK_UNTIL_HARD：
  // 常态断开棕色线，轻闪(3下)绝不触发 360；确认重闪拐弯且满足低速条件(或车速未标定时)瞬间放行 360
  if (cfg.allowInParkGear && veh.gear == GEAR_P) {
    applyHardware(false, false, nowMs, cfg.relayMinHoldMs, "P挡驻车放行");
    return;
  }

  if (veh.speedValid && m_status.highSpeedLatched) {
    m_lastHardTurnMs = 0;
    applyHardware(true, false, nowMs, cfg.relayMinHoldMs, "高速行驶屏蔽360");
    return;
  }

  if (m_status.hardTurnDetected) {
    // 重闪拐弯立即切回导通放行 360，跳过最小保持等待
    applyHardware(false, true, nowMs, cfg.relayMinHoldMs,
                  hardBy38A ? "重闪瞬时放行360(38A)" : "确认重闪放行360");
  } else if (inReleaseTail) {
    applyHardware(false, false, nowMs, cfg.relayMinHoldMs, "重闪结束尾延放行中");
  } else {
    applyHardware(true, false, nowMs, cfg.relayMinHoldMs,
                  isSingleTurn ? "轻闪屏蔽(未达重闪)" : "常态屏蔽(轻闪不进360)");
  }
}

void RelayGateController::getStatus(RelayGateStatus& out) const {
  out = m_status;
}
