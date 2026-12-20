#pragma once

#include <Arduino.h>

// ===================== 硬件引脚定义（严禁随意改动，见 AGENTS.md） =====================
namespace Pins {
static constexpr int CAN_TX = 4;  // SN65HVD230 CTX/TX
static constexpr int CAN_RX = 5;  // SN65HVD230 CRX/RX
static constexpr int RELAY  = 6;  // 1路 5V 继电器 IN（高电平 H 触发，COM-NC 串接棕色线）
                                  // LOW = 释放(导通/放行360/失效安全), HIGH = 吸合(断开/屏蔽360)
// 预留扩展 GPIO（避开 Strapping 引脚 2, 8, 9 及 USB 引脚 18, 19）
static constexpr int SPARE_1 = 7;
static constexpr int SPARE_2 = 10;
}  // namespace Pins

// ===================== 枚举类型 =====================
enum RelayOverrideMode : uint8_t {
  RELAY_OVERRIDE_AUTO  = 0,  // 自动门控
  RELAY_OVERRIDE_ALLOW = 1,  // 手动强制放行（GPIO6=LOW, COM-NC导通）
  RELAY_OVERRIDE_BLOCK = 2,  // 手动强制屏蔽（GPIO6=HIGH, COM-NC断开）
};

enum BlinkGatePolicy : uint8_t {
  BLINK_POLICY_SPEED_ONLY       = 0,  // 仅按车速滞回控制（低速放行，高速屏蔽）
  BLINK_POLICY_BLOCK_UNTIL_HARD = 1,  // 行车常态屏蔽，仅低速+确认重拨转向灯时放行 360
};

enum SpeedDecodeFormat : uint8_t {
  SPEED_FMT_DISABLED   = 0,  // 车速未标定（待实车采集 20/40 km/h 后启用）
  SPEED_FMT_UINT16_BE  = 1,  // 16位无符号大端
  SPEED_FMT_UINT16_LE  = 2,  // 16位无符号小端
  SPEED_FMT_UINT8      = 3,  // 8位无符号
};

// ===================== 持久化配置结构体（NVS） =====================
struct AppConfig {
  // 1. CAN 总线与安全总开关
  bool allowCanTx;            // 总线写入总保险（默认 false -> 强制 TWAI_MODE_LISTEN_ONLY）
  uint16_t canTimeoutMs;      // CAN 失联兜底超时（毫秒，默认 2000）

  // 2. 360 棕色线车速 + 轻重闪门控
  bool relayMasterEnable;     // 360 智能门控总开关（关闭则恒放行 LOW）
  uint8_t blinkPolicy;        // BlinkGatePolicy
  float speedBlockKmh;        // 屏蔽车速阈值（默认 15.0 km/h）
  float speedAllowKmh;        // 恢复放行车速阈值（默认 12.0 km/h，必须 < speedBlockKmh）
  uint8_t speedDebounceCount; // 车速过阈值连续帧防抖次数（默认 5）
  uint16_t relayMinHoldMs;    // 继电器防抖最小保持时间（默认 1000 ms）
  uint8_t hardTurnMinBlinks;  // 判定为“重闪拐弯”的最少闪烁次数（默认 4，避开 3 下轻闪）
  uint16_t hardTurnConfirmMs; // 判定为“重闪拐弯”的兜底持续时长（默认 2450 ms，留足 200ms 余量）
  uint16_t turnReleaseHoldMs; // 重闪回正后继电器保持导通尾延（默认 1200 ms，让 360 优雅退出）
  bool allowInParkGear;       // P 挡驻车是否始终放行 360（默认 false，便于原地验收轻重闪）
  bool fastHardTurnBy38A;     // 实验性：用 0x38A B2=0xD0 特征 0 秒瞬时识别重拨（默认 false）
  bool blockOnHazard;         // 双闪期间是否保持屏蔽 360（默认 true）

  // 3. 车速报文热配置（明天测完 20/40 km/h 后可在网页直接填入，免重新烧录）
  uint8_t speedFormat;        // SpeedDecodeFormat（默认 0=未标定）
  uint16_t speedCanId;        // 车速 CAN ID（默认 0x202 占位）
  uint8_t speedByteOffset;    // 起始字节偏移 0..7
  float speedScale;           // 比例系数（km/h = raw * scale + offset）
  float speedOffset;          // 偏移量

  // 4. ESS 急刹车双闪警示
  bool essEnable;             // ESS 状态机总开关
  bool essUseCanTx;           // ESS 是否通过 CAN 注入双闪（默认 false，且需 allowCanTx=true）
  float essMinSpeedKmh;       // ESS 最低触发车速（默认 50.0 km/h）
  float essDecelThresholdMs2; // ESS 触发减速度阈值（默认 6.0 m/s²）
  uint16_t essBrakeMinRaw;    // 0x167 制动压力相对 0x8000 增量阈值（默认 30）
  uint16_t essHoldReleaseMs;  // 松刹车后维持双闪时间（默认 3000 ms）

  // 5. 一拨转向灯“三闪变五闪”
  bool comfortBlinkEnable;    // 三闪变五闪开关（默认 false，且需 allowCanTx=true）
  uint16_t comfortCooldownMs; // 自触发冷却锁（默认 3500 ms，防死循环）

  // 6. 本地 Wi-Fi AP 配置
  char apSsid[24];
  char apPass[24];
};

class ConfigManager {
 public:
  void loadDefaults(AppConfig& cfg) const;
  void clamp(AppConfig& cfg) const;
  bool loadFromNvs(AppConfig& cfg);
  bool saveToNvs(const AppConfig& cfg);
  bool resetNvs(AppConfig& cfg);
};
