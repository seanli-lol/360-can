#include "comfort_blink.h"

void ComfortBlinkController::init() {
  m_status          = {};
  m_status.state    = CBF_IDLE;
  m_trackStartMs    = 0;
  m_extendStartMs   = 0;
  m_cooldownStartMs = 0;
  m_lastTxMs        = 0;
  m_peakBlinkCount  = 0;
  m_prevTurnDir     = TURN_OFF;
}

void ComfortBlinkController::update(uint32_t nowMs,
                                    const AppConfig& cfg,
                                    const VehicleState& veh,
                                    TwaiDriver& twai) {
  // 强制安全守卫：必须同时开启全局 TX 许可与三闪变五闪功能
  if (!cfg.allowCanTx || !cfg.comfortBlinkEnable || !veh.canOnline) {
    m_status.state            = CBF_IDLE;
    m_status.trackedDir       = TURN_OFF;
    m_status.cooldownRemainMs = 0;
    m_prevTurnDir             = veh.turnDir;
    return;
  }

  // 双闪介入时立即中止补闪并进入冷却锁
  if (veh.hazardSwitchOn || veh.turnDir == TURN_HAZARD) {
    m_status.state    = CBF_COOLDOWN;
    m_cooldownStartMs = nowMs;
    m_prevTurnDir     = veh.turnDir;
    return;
  }

  switch (m_status.state) {
    case CBF_IDLE:
      if ((m_prevTurnDir == TURN_OFF) &&
          (veh.turnDir == TURN_LEFT || veh.turnDir == TURN_RIGHT)) {
        m_status.state      = CBF_TRACKING;
        m_status.trackedDir = veh.turnDir;
        m_trackStartMs      = nowMs;
        m_peakBlinkCount    = veh.turnBlinkCount;
      }
      break;

    case CBF_TRACKING:
      if (veh.turnDir == m_status.trackedDir) {
        if (veh.turnBlinkCount > m_peakBlinkCount) {
          m_peakBlinkCount = veh.turnBlinkCount;
        }
        // 超过轻拨 3 下（说明用户是重拨拐弯），放弃补闪并等待结束
        if (m_peakBlinkCount >= 4 || (nowMs - m_trackStartMs > 2800)) {
          m_status.state    = CBF_COOLDOWN;
          m_cooldownStartMs = nowMs;
        }
      } else if (veh.turnDir == TURN_OFF) {
        uint32_t dur = nowMs - m_trackStartMs;
        // 实测福特锐际原车轻拨正好闪 3 下，总持续约 2100~2500 ms
        if (m_peakBlinkCount == 3 && dur >= 1500 && dur <= 2800) {
          m_status.state  = CBF_EXTENDING;
          m_extendStartMs = nowMs;
          m_lastTxMs      = 0;
          m_status.extendCount++;
          Serial.printf("[COMFORT] 检测到原车%s三闪结束，补发 2 次同侧闪烁\n",
                        FordCanDecoder::turnToString(m_status.trackedDir));
        } else {
          m_status.state      = CBF_IDLE;
          m_status.trackedDir = TURN_OFF;
        }
      } else {
        // 中途换向，取消本次补闪并冷却
        m_status.state    = CBF_COOLDOWN;
        m_cooldownStartMs = nowMs;
      }
      break;

    case CBF_EXTENDING: {
      // 用户若手动反向拨杆则立刻中止
      if (veh.turnDir != TURN_OFF && veh.turnDir != m_status.trackedDir) {
        m_status.state    = CBF_COOLDOWN;
        m_cooldownStartMs = nowMs;
        break;
      }
      // 补发约 2 次闪烁周期（~1450 ms），实际发送帧待实车验证 TX 网关支持后按需微调
      if (nowMs - m_extendStartMs >= 1450) {
        m_status.state    = CBF_COOLDOWN;
        m_cooldownStartMs = nowMs;
        break;
      }
      if (m_lastTxMs == 0 || (nowMs - m_lastTxMs >= 300)) {
        m_lastTxMs        = nowMs;
        twai_message_t tx = {};
        tx.identifier       = FordCanId::BODY_STATUS;  // 0x38A 占位，实车 TX 验证后可调整为目标注入 ID
        tx.data_length_code = 8;
        tx.data[0]          = 0x40;
        tx.data[3]          = (m_status.trackedDir == TURN_LEFT) ? 0x51 : 0x61;
        twai.transmit(tx);
      }
      break;
    }

    case CBF_COOLDOWN: {
      uint32_t elapsed = nowMs - m_cooldownStartMs;
      if (elapsed >= cfg.comfortCooldownMs) {
        m_status.state            = CBF_IDLE;
        m_status.trackedDir       = TURN_OFF;
        m_status.cooldownRemainMs = 0;
      } else {
        m_status.cooldownRemainMs = static_cast<uint16_t>(cfg.comfortCooldownMs - elapsed);
      }
      break;
    }
  }

  m_prevTurnDir = veh.turnDir;
}

void ComfortBlinkController::getStatus(ComfortBlinkStatus& out) const {
  out = m_status;
}

const char* ComfortBlinkController::stateToString(ComfortBlinkState s) {
  switch (s) {
    case CBF_TRACKING:  return "跟踪轻拨";
    case CBF_EXTENDING: return "补闪中";
    case CBF_COOLDOWN:  return "冷却锁";
    default:            return "空闲";
  }
}
