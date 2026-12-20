#pragma once

#include <Arduino.h>
#include <driver/twai.h>

#include "config.h"

// ===================== 福特锐际 500 kbps HS-CAN 已确认报文 ID =====================
namespace FordCanId {
static constexpr uint32_t GEAR_PRIMARY    = 0x171;  // B1 & 0xF0: 00=P, 20=R, 40=N, 60=D
static constexpr uint32_t BRAKE_PRESSURE  = 0x167;  // B1..2 (uint16 BE): 7FFB=未踩, >=8000 线性增大
static constexpr uint32_t BRAKE_LEVEL     = 0x262;  // B0 & B1: 00=未踩, 随踩深线性增至 0C+
static constexpr uint32_t REVERSE_SPEED_A = 0x202;  // B0: 0C=R挡, 04=非R挡 (同时为车速候选)
static constexpr uint32_t TURN_LAMP       = 0x3B2;  // 实时左右转向灯闪烁状态
static constexpr uint32_t BODY_STATUS     = 0x38A;  // B0&0F=挡位, B3&30=左右转状态
static constexpr uint32_t HAZARD_SWITCH   = 0x38D;  // B7 bit0: F1=双闪开, F0=双闪关
static constexpr uint32_t TPMS_PRESSURE   = 0x3B5;  // 四轮胎压 (kPa): B1, B3, B5, B7
// 车速候选监视 ID（供明天实车在 Web 页面直接核对标定）
static constexpr uint32_t SPEED_CAND_20C  = 0x20C;
static constexpr uint32_t SPEED_CAND_216  = 0x216;
static constexpr uint32_t SPEED_CAND_204  = 0x204;
static constexpr uint32_t SPEED_CAND_416  = 0x416;
static constexpr uint32_t SPEED_CAND_412  = 0x412;
}  // namespace FordCanId

enum GearPosition : uint8_t {
  GEAR_UNKNOWN = 0,
  GEAR_P       = 1,
  GEAR_R       = 2,
  GEAR_N       = 3,
  GEAR_D       = 4,
};

enum TurnDirection : uint8_t {
  TURN_OFF    = 0,
  TURN_LEFT   = 1,
  TURN_RIGHT  = 2,
  TURN_HAZARD = 3,
};

struct SpeedCandidateFrame {
  uint32_t id;
  bool seen;
  uint8_t dlc;
  uint8_t data[8];
  uint32_t lastSeenMs;
};

static constexpr uint8_t SPEED_CANDIDATE_COUNT = 6;

// ===================== 实时车辆状态快照 =====================
struct VehicleState {
  // 在线与通信时间戳
  uint32_t lastAnyFrameMs;
  bool canOnline;

  // 挡位（0x171 主，0x38A/0x202 辅）
  GearPosition gear;
  bool reverseFlag202;
  uint32_t lastGearMs;

  // 转向灯与双闪（0x3B2 + 0x38A + 0x38D）
  TurnDirection turnDir;
  bool leftLampOn;
  bool rightLampOn;
  bool leftCycleActive;
  bool rightCycleActive;
  bool hazardSwitchOn;
  uint32_t turnActiveStartMs;   // 当前同侧转向灯连续激活起始时刻
  uint16_t turnActiveDurationMs;
  uint8_t turnBlinkCount;       // 本次连续激活累计点亮次数
  uint8_t body38AByte2AtStart;  // 记录转向起始瞬间 0x38A B2（用于复核轻/重拨特征）

  // 刹车状态（0x167 + 0x262）
  bool brakePressed;
  uint16_t brakeRaw167;         // 0x167 B1..2 原始值（未踩约 0x7FFB）
  int16_t brakePressureDelta;   // 相对 0x8000 的制动压力增量（未踩 <= 0，踩下 > 0）
  uint8_t brakeLevel262;        // 0x262 B0 线性等级（0x00..0xFF）
  uint32_t lastBrakeMs;

  // 车速（待明天 20/40 km/h 快照标定后启用）
  bool speedValid;
  float speedKmh;
  uint32_t speedFrameSeq;       // 每收到一帧有效车速自增，供防抖与滑动窗口采样
  uint32_t lastSpeedMs;

  // 四轮胎压（0x3B5 附赠彩蛋，单位 kPa）
  bool tpmsValid;
  uint16_t tpmsKpa[4];

  // 车速候选原始帧（供 Web 页面明日实车标定查看）
  SpeedCandidateFrame speedCandidates[SPEED_CANDIDATE_COUNT];
};

class FordCanDecoder {
 public:
  void init(VehicleState& st);
  void decodeFrame(const twai_message_t& msg, uint32_t nowMs, const AppConfig& cfg, VehicleState& st);
  void updateTimeouts(uint32_t nowMs, const AppConfig& cfg, VehicleState& st);

  static const char* gearToString(GearPosition g);
  static const char* turnToString(TurnDirection d);

 private:
  uint8_t m_prev38ATurnNib = 0;
  void decodeGear171(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeBody38A(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeTurn3B2(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeHazard38D(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeBrake167(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeBrake262(const uint8_t* d, uint8_t dlc, uint32_t nowMs, VehicleState& st);
  void decodeReverse202(const uint8_t* d, uint8_t dlc, VehicleState& st);
  void decodeTpms3B5(const uint8_t* d, uint8_t dlc, VehicleState& st);
  void decodeConfiguredSpeed(const twai_message_t& msg, uint32_t nowMs, const AppConfig& cfg, VehicleState& st);
  void captureSpeedCandidate(const twai_message_t& msg, uint32_t nowMs, VehicleState& st);
};
