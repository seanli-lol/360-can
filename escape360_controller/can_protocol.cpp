#include "can_protocol.h"

#include <cstring>

namespace {
static constexpr uint32_t SPEED_CANDIDATE_IDS[SPEED_CANDIDATE_COUNT] = {
    FordCanId::REVERSE_SPEED_A,  // 0x202
    FordCanId::SPEED_CAND_20C,   // 0x20C
    FordCanId::SPEED_CAND_216,   // 0x216
    FordCanId::SPEED_CAND_204,   // 0x204
    FordCanId::SPEED_CAND_416,   // 0x416
    FordCanId::SPEED_CAND_412,   // 0x412
};
}  // namespace

void FordCanDecoder::init(VehicleState& st) {
  memset(&st, 0, sizeof(VehicleState));
  m_prev38ATurnNib = 0;
  st.gear          = GEAR_UNKNOWN;
  st.turnDir    = TURN_OFF;
  st.brakeRaw167 = 0x7FFB;
  for (uint8_t i = 0; i < SPEED_CANDIDATE_COUNT; i++) {
    st.speedCandidates[i].id = SPEED_CANDIDATE_IDS[i];
  }
}

void FordCanDecoder::decodeFrame(const twai_message_t& msg,
                                 uint32_t nowMs,
                                 const AppConfig& cfg,
                                 VehicleState& st) {
  if (msg.rtr || msg.extd) {
    return;
  }

  st.lastAnyFrameMs = nowMs;
  st.canOnline      = true;

  const uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
  const uint8_t* d  = msg.data;

  switch (msg.identifier) {
    case FordCanId::GEAR_PRIMARY:
      decodeGear171(d, dlc, nowMs, st);
      break;
    case FordCanId::BODY_STATUS:
      decodeBody38A(d, dlc, nowMs, st);
      break;
    case FordCanId::TURN_LAMP:
      decodeTurn3B2(d, dlc, nowMs, st);
      break;
    case FordCanId::HAZARD_SWITCH:
      decodeHazard38D(d, dlc, nowMs, st);
      break;
    case FordCanId::BRAKE_PRESSURE:
      decodeBrake167(d, dlc, nowMs, st);
      break;
    case FordCanId::BRAKE_LEVEL:
      decodeBrake262(d, dlc, nowMs, st);
      break;
    case FordCanId::REVERSE_SPEED_A:
      decodeReverse202(d, dlc, st);
      break;
    case FordCanId::TPMS_PRESSURE:
      decodeTpms3B5(d, dlc, st);
      break;
    default:
      break;
  }

  captureSpeedCandidate(msg, nowMs, st);
  decodeConfiguredSpeed(msg, nowMs, cfg, st);
}

void FordCanDecoder::updateTimeouts(uint32_t nowMs, const AppConfig& cfg, VehicleState& st) {
  if (st.lastAnyFrameMs == 0 || (nowMs - st.lastAnyFrameMs > cfg.canTimeoutMs)) {
    st.canOnline = false;
  }

  if (st.speedValid && (nowMs - st.lastSpeedMs > cfg.canTimeoutMs)) {
    st.speedValid = false;
  }

  if (st.turnDir != TURN_OFF && st.turnActiveStartMs > 0) {
    uint32_t elapsed = nowMs - st.turnActiveStartMs;
    st.turnActiveDurationMs = (elapsed > 60000) ? 60000 : static_cast<uint16_t>(elapsed);
  } else {
    st.turnActiveDurationMs = 0;
  }
}

void FordCanDecoder::decodeGear171(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 2) return;
  uint8_t g = d[1] & 0xF0;
  switch (g) {
    case 0x00: st.gear = GEAR_P; break;
    case 0x20: st.gear = GEAR_R; break;
    case 0x40: st.gear = GEAR_N; break;
    case 0x60: st.gear = GEAR_D; break;
    default: break;
  }
  st.lastGearMs = nowMs;
}

void FordCanDecoder::decodeBody38A(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 4) return;

  // 若 0x171 长时间未更新，用 0x38A B0 低4位兜底挡位
  if (st.lastGearMs == 0 || (nowMs - st.lastGearMs > 1000)) {
    switch (d[0] & 0x0F) {
      case 0x00: st.gear = GEAR_P; break;
      case 0x01: st.gear = GEAR_R; break;
      case 0x02: st.gear = GEAR_N; break;
      case 0x03: st.gear = GEAR_D; break;
      default: break;
    }
  }

  // 在 0x38A 自身转向位上升沿记录 Byte 2（不受 0x3B2 到达先后顺序影响）
  uint8_t turnNib = d[3] & 0x30;
  if (m_prev38ATurnNib == 0 && (turnNib == 0x10 || turnNib == 0x20)) {
    st.body38AByte2AtStart = d[2];
  } else if (turnNib == 0 && st.turnDir == TURN_OFF) {
    st.body38AByte2AtStart = 0;
  }
  m_prev38ATurnNib = turnNib;
}

void FordCanDecoder::decodeTurn3B2(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 8) return;

  // 实测 0x3B2 静止: 44 88 C0 0C 10 00 00 02
  // 左转: B1=8B(亮)/89(灭), B6=40(亮)/00(灭)
  // 右转: B4=18(亮)/10(灭), B7=C2(亮)/42(灭)
  // 双闪: B1=8A(亮)/89(灭), B4=18(亮)/10(灭), B6=40(亮)/00(灭), B7=82(亮)/42(灭)
  bool prevLeftLamp  = st.leftLampOn;
  bool prevRightLamp = st.rightLampOn;

  bool leftLamp   = (d[6] & 0x40) != 0;
  bool rightLamp  = (d[4] & 0x08) != 0;
  bool leftCycle  = ((d[1] & 0x03) != 0) || leftLamp;
  bool rightCycle = ((d[7] & 0xC0) != 0) || rightLamp;

  st.leftLampOn       = leftLamp;
  st.rightLampOn      = rightLamp;
  st.leftCycleActive  = leftCycle;
  st.rightCycleActive = rightCycle;

  TurnDirection newDir = TURN_OFF;
  if (st.hazardSwitchOn || (leftCycle && rightCycle)) {
    newDir = TURN_HAZARD;
  } else if (leftCycle) {
    newDir = TURN_LEFT;
  } else if (rightCycle) {
    newDir = TURN_RIGHT;
  }

  if (newDir != st.turnDir) {
    st.turnDir = newDir;
    if (newDir == TURN_LEFT || newDir == TURN_RIGHT) {
      st.turnActiveStartMs = nowMs;
      st.turnBlinkCount    = (leftLamp || rightLamp) ? 1 : 0;
    } else {
      st.turnActiveStartMs    = 0;
      st.turnActiveDurationMs = 0;
      st.turnBlinkCount       = 0;
    }
  } else if (newDir == TURN_LEFT && leftLamp && !prevLeftLamp) {
    if (st.turnBlinkCount < 255) st.turnBlinkCount++;
  } else if (newDir == TURN_RIGHT && rightLamp && !prevRightLamp) {
    if (st.turnBlinkCount < 255) st.turnBlinkCount++;
  }
}

void FordCanDecoder::decodeHazard38D(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 8) return;
  (void)nowMs;
  st.hazardSwitchOn = (d[7] & 0x01) != 0;
  if (st.hazardSwitchOn) {
    st.turnDir = TURN_HAZARD;
  }
}

void FordCanDecoder::decodeBrake167(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 3) return;
  uint16_t raw = (static_cast<uint16_t>(d[1]) << 8) | d[2];
  st.brakeRaw167 = raw;
  int32_t delta  = static_cast<int32_t>(raw) - 0x8000;
  if (delta < -32768) delta = -32768;
  if (delta > 32767) delta = 32767;
  st.brakePressureDelta = static_cast<int16_t>(delta);
  // 实测未踩 0x7FFB(-5)，踩下 >= 0x8000(0+)；留微小死区防零漂误触发
  st.brakePressed = (delta >= 2) || (st.brakeLevel262 >= 2);
  st.lastBrakeMs  = nowMs;
}

void FordCanDecoder::decodeBrake262(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st) {
  if (dlc < 2) return;
  st.brakeLevel262 = d[0];
  if (d[0] >= 2) {
    st.brakePressed = true;
  } else if (st.brakePressureDelta < 2) {
    st.brakePressed = false;
  }
  st.lastBrakeMs = nowMs;
}

void FordCanDecoder::decodeReverse202(const uint8_t* d, uint8_t dlc, VehicleState& st) {
  if (dlc < 1) return;
  st.reverseFlag202 = (d[0] & 0x08) != 0;
}

void FordCanDecoder::decodeTpms3B5(const uint8_t* d, uint8_t dlc, VehicleState& st) {
  if (dlc < 8) return;
  st.tpmsKpa[0] = (static_cast<uint16_t>(d[0]) << 8) | d[1];
  st.tpmsKpa[1] = (static_cast<uint16_t>(d[2]) << 8) | d[3];
  st.tpmsKpa[2] = (static_cast<uint16_t>(d[4]) << 8) | d[5];
  st.tpmsKpa[3] = (static_cast<uint16_t>(d[6]) << 8) | d[7];
  st.tpmsValid  = true;
}

void FordCanDecoder::decodeConfiguredSpeed(const twai_message_t& msg,
                                           uint32_t nowMs,
                                           const AppConfig& cfg,
                                           VehicleState& st) {
  if (cfg.speedFormat == SPEED_FMT_DISABLED) {
    st.speedValid = false;
    return;
  }
  if (msg.identifier != cfg.speedCanId) {
    return;
  }
  const uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
  const uint8_t off = cfg.speedByteOffset;

  uint16_t raw = 0;
  if (cfg.speedFormat == SPEED_FMT_UINT8) {
    if (off >= dlc) return;
    raw = msg.data[off];
  } else if (cfg.speedFormat == SPEED_FMT_UINT16_BE) {
    if (off + 1 >= dlc) return;
    raw = (static_cast<uint16_t>(msg.data[off]) << 8) | msg.data[off + 1];
  } else if (cfg.speedFormat == SPEED_FMT_UINT16_LE) {
    if (off + 1 >= dlc) return;
    raw = (static_cast<uint16_t>(msg.data[off + 1]) << 8) | msg.data[off];
  } else {
    return;
  }

  float kmh = static_cast<float>(raw) * cfg.speedScale + cfg.speedOffset;
  if (kmh < 0.0f) kmh = 0.0f;
  if (kmh > 300.0f) return;  // 丢弃异常野值

  st.speedKmh   = kmh;
  st.speedValid = true;
  st.speedFrameSeq++;
  st.lastSpeedMs = nowMs;
}

void FordCanDecoder::captureSpeedCandidate(const twai_message_t& msg,
                                           uint32_t nowMs,
                                           VehicleState& st) {
  for (uint8_t i = 0; i < SPEED_CANDIDATE_COUNT; i++) {
    if (st.speedCandidates[i].id == msg.identifier) {
      uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
      st.speedCandidates[i].seen       = true;
      st.speedCandidates[i].dlc        = dlc;
      st.speedCandidates[i].lastSeenMs = nowMs;
      memcpy(st.speedCandidates[i].data, msg.data, dlc);
      break;
    }
  }
}

const char* FordCanDecoder::gearToString(GearPosition g) {
  switch (g) {
    case GEAR_P: return "P";
    case GEAR_R: return "R";
    case GEAR_N: return "N";
    case GEAR_D: return "D";
    default: return "?";
  }
}

const char* FordCanDecoder::turnToString(TurnDirection d) {
  switch (d) {
    case TURN_LEFT:   return "左转";
    case TURN_RIGHT:  return "右转";
    case TURN_HAZARD: return "双闪";
    default:          return "关闭";
  }
}
