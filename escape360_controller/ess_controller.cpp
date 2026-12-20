#include "ess_controller.h"

#include <cstring>

void EssController::init() {
  memset(m_ring, 0, sizeof(m_ring));
  m_ringHead         = 0;
  m_ringCount        = 0;
  m_lastSampleMs     = 0;
  m_status           = {};
  m_status.state     = ESS_IDLE;
  m_highDecelStartMs = 0;
  m_holdStartMs      = 0;
  m_lastTxMs         = 0;
}

void EssController::pushSpeedSample(uint32_t nowMs, float speedKmh) {
  if (m_lastSampleMs != 0 && (nowMs - m_lastSampleMs < 80)) {
    return;
  }
  m_lastSampleMs            = nowMs;
  m_ring[m_ringHead].tsMs   = nowMs;
  m_ring[m_ringHead].speedKmh = speedKmh;
  m_ringHead                = (m_ringHead + 1) % WINDOW_SIZE;
  if (m_ringCount < WINDOW_SIZE) {
    m_ringCount++;
  }
}

float EssController::computeDecelMs2(uint32_t nowMs) const {
  if (m_ringCount < 3) {
    return 0.0f;
  }

  // 取最新样本与约 350~800ms 前的最合适样本计算平均减速度
  uint8_t newestIdx = (m_ringHead + WINDOW_SIZE - 1) % WINDOW_SIZE;
  const SpeedSample& newest = m_ring[newestIdx];

  const SpeedSample* ref = nullptr;
  for (uint8_t i = 1; i < m_ringCount; i++) {
    uint8_t idx = (newestIdx + WINDOW_SIZE - i) % WINDOW_SIZE;
    uint32_t dt = newest.tsMs - m_ring[idx].tsMs;
    if (dt >= 350 && dt <= 1000) {
      ref = &m_ring[idx];
      break;
    }
  }
  if (ref == nullptr || (nowMs - newest.tsMs > 600)) {
    return 0.0f;
  }

  float dtSec = static_cast<float>(newest.tsMs - ref->tsMs) / 1000.0f;
  if (dtSec <= 0.1f) {
    return 0.0f;
  }
  // (v_old - v_new) km/h / 3.6 / dtSec -> 正值代表减速 m/s²
  float dvMs = (ref->speedKmh - newest.speedKmh) / 3.6f;
  return (dvMs > 0.0f) ? (dvMs / dtSec) : 0.0f;
}

void EssController::sendHazardFrameIfPermitted(bool enable,
                                               uint32_t nowMs,
                                               const AppConfig& cfg,
                                               TwaiDriver& twai) {
  // 严格安全守卫：必须同时开启 allowCanTx 且 essUseCanTx，且经实车验证 TX 安全后才发送
  if (!cfg.allowCanTx || !cfg.essUseCanTx) {
    m_status.txCommanded = false;
    return;
  }
  if (nowMs - m_lastTxMs < 200) {
    return;
  }
  m_lastTxMs = nowMs;

  // 实测 0x38D Byte7: F1=双闪开, F0=双闪关（具体网关写入兼容性需后续实车单独验证）
  twai_message_t tx = {};
  tx.identifier       = FordCanId::HAZARD_SWITCH;
  tx.data_length_code = 8;
  tx.data[0]          = 0x20;
  tx.data[7]          = enable ? 0xF1 : 0xF0;

  if (twai.transmit(tx)) {
    m_status.txCommanded = enable;
  }
}

void EssController::update(uint32_t nowMs,
                           const AppConfig& cfg,
                           const VehicleState& veh,
                           TwaiDriver& twai) {
  if (!cfg.essEnable || !veh.canOnline || !veh.speedValid) {
    if (m_status.state == ESS_ACTIVE || m_status.state == ESS_HOLDING) {
      sendHazardFrameIfPermitted(false, nowMs, cfg, twai);
    }
    m_status.state       = ESS_IDLE;
    m_status.decelMs2    = 0.0f;
    m_status.txCommanded = false;
    m_highDecelStartMs   = 0;
    return;
  }

  pushSpeedSample(nowMs, veh.speedKmh);
  m_status.decelMs2 = computeDecelMs2(nowMs);

  const bool hardBrake = veh.brakePressed &&
                         (veh.brakePressureDelta >= static_cast<int16_t>(cfg.essBrakeMinRaw));

  switch (m_status.state) {
    case ESS_IDLE:
      if (veh.speedKmh >= cfg.essMinSpeedKmh) {
        m_status.state = ESS_ARMED;
      }
      break;

    case ESS_ARMED:
      if (veh.speedKmh < cfg.essMinSpeedKmh * 0.7f && !hardBrake) {
        m_status.state     = ESS_IDLE;
        m_highDecelStartMs = 0;
        break;
      }
      if (hardBrake && m_status.decelMs2 >= cfg.essDecelThresholdMs2) {
        if (m_highDecelStartMs == 0) {
          m_highDecelStartMs = nowMs;
        } else if (nowMs - m_highDecelStartMs >= 200) {
          m_status.state = ESS_ACTIVE;
          m_status.triggerCount++;
          Serial.printf("[ESS] 触发急刹警示! 车速=%.1f km/h 减速度=%.2f m/s² 刹车增量=%d\n",
                        veh.speedKmh, m_status.decelMs2, veh.brakePressureDelta);
          sendHazardFrameIfPermitted(true, nowMs, cfg, twai);
        }
      } else {
        m_highDecelStartMs = 0;
      }
      break;

    case ESS_ACTIVE:
      sendHazardFrameIfPermitted(true, nowMs, cfg, twai);
      if (!veh.brakePressed || (veh.speedKmh < 5.0f && m_status.decelMs2 < 1.0f)) {
        m_status.state = ESS_HOLDING;
        m_holdStartMs  = nowMs;
      }
      break;

    case ESS_HOLDING:
      if (hardBrake && m_status.decelMs2 >= cfg.essDecelThresholdMs2) {
        m_status.state = ESS_ACTIVE;
      } else if (nowMs - m_holdStartMs >= cfg.essHoldReleaseMs) {
        sendHazardFrameIfPermitted(false, nowMs, cfg, twai);
        m_status.state       = ESS_IDLE;
        m_status.txCommanded = false;
        Serial.println("[ESS] 急刹警示退出");
      }
      break;
  }
}

void EssController::getStatus(EssStatus& out) const {
  out = m_status;
}

const char* EssController::stateToString(EssState s) {
  switch (s) {
    case ESS_ARMED:   return "待命(高速)";
    case ESS_ACTIVE:  return "急刹触发中";
    case ESS_HOLDING: return "延时保持中";
    default:          return "空闲";
  }
}
