#include "config.h"

#include <Preferences.h>
#include <cstring>

namespace {
static constexpr const char* NVS_NAMESPACE = "esc360";
static constexpr uint32_t CONFIG_VERSION   = 2;

template <typename T>
T clampVal(T v, T lo, T hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
}  // namespace

void ConfigManager::loadDefaults(AppConfig& cfg) const {
  memset(&cfg, 0, sizeof(AppConfig));

  // 安全默认：强制只听，未验证前绝不发 CAN 帧
  cfg.allowCanTx   = false;
  cfg.canTimeoutMs = 2000;

  // 360 门控默认参数（已实车标定：30 km/h 以上屏蔽，27 km/h 以下放行）
  cfg.relayMasterEnable  = true;
  cfg.blinkPolicy        = BLINK_POLICY_SPEED_ONLY;
  cfg.speedBlockKmh      = 30.0f;
  cfg.speedAllowKmh      = 27.0f;
  cfg.speedDebounceCount = 5;
  cfg.relayMinHoldMs     = 1000;
  cfg.hardTurnMinBlinks  = 4;
  cfg.hardTurnConfirmMs  = 2450;
  cfg.turnReleaseHoldMs  = 1200;
  cfg.allowInParkGear    = false;
  cfg.fastHardTurnBy38A  = false;
  cfg.blockOnHazard      = true;

  // 福特锐际实测确认的车速报文：0x202 Byte 6..7 (uint16 BE) * 0.01 km/h
  cfg.speedFormat     = SPEED_FMT_UINT16_BE;
  cfg.speedCanId      = 0x202;
  cfg.speedByteOffset = 6;
  cfg.speedScale      = 0.01f;
  cfg.speedOffset     = 0.0f;

  // ESS 默认参数（TX 默认关闭）
  cfg.essEnable            = true;
  cfg.essUseCanTx          = false;
  cfg.essMinSpeedKmh       = 50.0f;
  cfg.essDecelThresholdMs2 = 6.0f;
  cfg.essBrakeMinRaw       = 30;
  cfg.essHoldReleaseMs     = 3000;

  // 三闪变五闪默认关闭（需验证副驾总线支持 TX 后开启）
  cfg.comfortBlinkEnable = false;
  cfg.comfortCooldownMs  = 3500;

  strncpy(cfg.apSsid, "Escape360-CAN", sizeof(cfg.apSsid) - 1);
  strncpy(cfg.apPass, "12345678", sizeof(cfg.apPass) - 1);
}

void ConfigManager::clamp(AppConfig& cfg) const {
  cfg.canTimeoutMs = clampVal<uint16_t>(cfg.canTimeoutMs, 500, 10000);

  if (cfg.blinkPolicy > BLINK_POLICY_BLOCK_UNTIL_HARD) {
    cfg.blinkPolicy = BLINK_POLICY_BLOCK_UNTIL_HARD;
  }

  cfg.speedBlockKmh = clampVal<float>(cfg.speedBlockKmh, 5.0f, 80.0f);
  cfg.speedAllowKmh = clampVal<float>(cfg.speedAllowKmh, 0.0f, cfg.speedBlockKmh - 1.0f);
  cfg.speedDebounceCount = clampVal<uint8_t>(cfg.speedDebounceCount, 1, 30);
  cfg.relayMinHoldMs     = clampVal<uint16_t>(cfg.relayMinHoldMs, 200, 5000);
  cfg.hardTurnMinBlinks  = clampVal<uint8_t>(cfg.hardTurnMinBlinks, 2, 8);
  cfg.hardTurnConfirmMs  = clampVal<uint16_t>(cfg.hardTurnConfirmMs, 500, 6000);
  cfg.turnReleaseHoldMs  = clampVal<uint16_t>(cfg.turnReleaseHoldMs, 0, 5000);

  if (cfg.speedFormat > SPEED_FMT_UINT8) {
    cfg.speedFormat = SPEED_FMT_DISABLED;
  }
  cfg.speedCanId      = clampVal<uint16_t>(cfg.speedCanId, 0x001, 0x7FF);
  cfg.speedByteOffset = clampVal<uint8_t>(cfg.speedByteOffset, 0, 7);
  if ((cfg.speedFormat == SPEED_FMT_UINT16_BE || cfg.speedFormat == SPEED_FMT_UINT16_LE) &&
      cfg.speedByteOffset > 6) {
    cfg.speedByteOffset = 6;
  }
  cfg.speedScale  = clampVal<float>(cfg.speedScale, 0.0001f, 10.0f);
  cfg.speedOffset = clampVal<float>(cfg.speedOffset, -100.0f, 100.0f);

  cfg.essMinSpeedKmh       = clampVal<float>(cfg.essMinSpeedKmh, 20.0f, 120.0f);
  cfg.essDecelThresholdMs2 = clampVal<float>(cfg.essDecelThresholdMs2, 2.5f, 12.0f);
  cfg.essBrakeMinRaw       = clampVal<uint16_t>(cfg.essBrakeMinRaw, 5, 500);
  cfg.essHoldReleaseMs     = clampVal<uint16_t>(cfg.essHoldReleaseMs, 1000, 10000);

  cfg.comfortCooldownMs = clampVal<uint16_t>(cfg.comfortCooldownMs, 1500, 10000);

  // 安全互锁：未开启全局 TX 许可时，强制关闭所有 TX 子开关
  if (!cfg.allowCanTx) {
    cfg.essUseCanTx        = false;
    cfg.comfortBlinkEnable = false;
  }

  cfg.apSsid[sizeof(cfg.apSsid) - 1] = '\0';
  cfg.apPass[sizeof(cfg.apPass) - 1] = '\0';
  if (strlen(cfg.apSsid) < 3) {
    strncpy(cfg.apSsid, "Escape360-CAN", sizeof(cfg.apSsid) - 1);
  }
  if (strlen(cfg.apPass) < 8) {
    strncpy(cfg.apPass, "12345678", sizeof(cfg.apPass) - 1);
  }
}

bool ConfigManager::loadFromNvs(AppConfig& cfg) {
  loadDefaults(cfg);

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) {
    return false;
  }

  uint32_t ver = prefs.getUInt("ver", 0);
  if (ver != CONFIG_VERSION) {
    prefs.end();
    return false;
  }

  cfg.allowCanTx   = prefs.getBool("allowTx", cfg.allowCanTx);
  cfg.canTimeoutMs = prefs.getUShort("canTo", cfg.canTimeoutMs);

  cfg.relayMasterEnable  = prefs.getBool("rlyEn", cfg.relayMasterEnable);
  cfg.blinkPolicy        = prefs.getUChar("blkPol", cfg.blinkPolicy);
  cfg.speedBlockKmh      = prefs.getFloat("spdBlk", cfg.speedBlockKmh);
  cfg.speedAllowKmh      = prefs.getFloat("spdAlw", cfg.speedAllowKmh);
  cfg.speedDebounceCount = prefs.getUChar("spdDeb", cfg.speedDebounceCount);
  cfg.relayMinHoldMs     = prefs.getUShort("rlyHld", cfg.relayMinHoldMs);
  cfg.hardTurnMinBlinks  = prefs.getUChar("hdBlk", cfg.hardTurnMinBlinks);
  cfg.hardTurnConfirmMs  = prefs.getUShort("hdTrn", cfg.hardTurnConfirmMs);
  cfg.turnReleaseHoldMs  = prefs.getUShort("trnRel", cfg.turnReleaseHoldMs);
  cfg.allowInParkGear    = prefs.getBool("alwPrk", cfg.allowInParkGear);
  cfg.fastHardTurnBy38A  = prefs.getBool("fst38a", cfg.fastHardTurnBy38A);
  cfg.blockOnHazard      = prefs.getBool("blkHaz", cfg.blockOnHazard);

  cfg.speedFormat     = prefs.getUChar("spdFmt", cfg.speedFormat);
  cfg.speedCanId      = prefs.getUShort("spdId", cfg.speedCanId);
  cfg.speedByteOffset = prefs.getUChar("spdOff", cfg.speedByteOffset);
  cfg.speedScale      = prefs.getFloat("spdScl", cfg.speedScale);
  cfg.speedOffset     = prefs.getFloat("spdBia", cfg.speedOffset);

  cfg.essEnable            = prefs.getBool("essEn", cfg.essEnable);
  cfg.essUseCanTx          = prefs.getBool("essTx", cfg.essUseCanTx);
  cfg.essMinSpeedKmh       = prefs.getFloat("essSpd", cfg.essMinSpeedKmh);
  cfg.essDecelThresholdMs2 = prefs.getFloat("essDec", cfg.essDecelThresholdMs2);
  cfg.essBrakeMinRaw       = prefs.getUShort("essBrk", cfg.essBrakeMinRaw);
  cfg.essHoldReleaseMs     = prefs.getUShort("essHld", cfg.essHoldReleaseMs);

  cfg.comfortBlinkEnable = prefs.getBool("cmfEn", cfg.comfortBlinkEnable);
  cfg.comfortCooldownMs  = prefs.getUShort("cmfCd", cfg.comfortCooldownMs);

  String ssid = prefs.getString("apSsid", cfg.apSsid);
  String pass = prefs.getString("apPass", cfg.apPass);
  strncpy(cfg.apSsid, ssid.c_str(), sizeof(cfg.apSsid) - 1);
  strncpy(cfg.apPass, pass.c_str(), sizeof(cfg.apPass) - 1);

  prefs.end();
  clamp(cfg);
  return true;
}

bool ConfigManager::saveToNvs(const AppConfig& cfgIn) {
  AppConfig cfg = cfgIn;
  clamp(cfg);

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    return false;
  }

  prefs.putUInt("ver", CONFIG_VERSION);
  prefs.putBool("allowTx", cfg.allowCanTx);
  prefs.putUShort("canTo", cfg.canTimeoutMs);

  prefs.putBool("rlyEn", cfg.relayMasterEnable);
  prefs.putUChar("blkPol", cfg.blinkPolicy);
  prefs.putFloat("spdBlk", cfg.speedBlockKmh);
  prefs.putFloat("spdAlw", cfg.speedAllowKmh);
  prefs.putUChar("spdDeb", cfg.speedDebounceCount);
  prefs.putUShort("rlyHld", cfg.relayMinHoldMs);
  prefs.putUChar("hdBlk", cfg.hardTurnMinBlinks);
  prefs.putUShort("hdTrn", cfg.hardTurnConfirmMs);
  prefs.putUShort("trnRel", cfg.turnReleaseHoldMs);
  prefs.putBool("alwPrk", cfg.allowInParkGear);
  prefs.putBool("fst38a", cfg.fastHardTurnBy38A);
  prefs.putBool("blkHaz", cfg.blockOnHazard);

  prefs.putUChar("spdFmt", cfg.speedFormat);
  prefs.putUShort("spdId", cfg.speedCanId);
  prefs.putUChar("spdOff", cfg.speedByteOffset);
  prefs.putFloat("spdScl", cfg.speedScale);
  prefs.putFloat("spdBia", cfg.speedOffset);

  prefs.putBool("essEn", cfg.essEnable);
  prefs.putBool("essTx", cfg.essUseCanTx);
  prefs.putFloat("essSpd", cfg.essMinSpeedKmh);
  prefs.putFloat("essDec", cfg.essDecelThresholdMs2);
  prefs.putUShort("essBrk", cfg.essBrakeMinRaw);
  prefs.putUShort("essHld", cfg.essHoldReleaseMs);

  prefs.putBool("cmfEn", cfg.comfortBlinkEnable);
  prefs.putUShort("cmfCd", cfg.comfortCooldownMs);

  prefs.putString("apSsid", cfg.apSsid);
  prefs.putString("apPass", cfg.apPass);

  prefs.end();
  return true;
}

bool ConfigManager::resetNvs(AppConfig& cfg) {
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false)) {
    prefs.clear();
    prefs.end();
  }
  loadDefaults(cfg);
  return saveToNvs(cfg);
}
