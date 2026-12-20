/*
 * 福特锐际 360 全景智能控制与副驾 CAN 扩展 — 阶段三：四合一正式固件
 *
 * 架构亮点：
 *   1. FreeRTOS 实时任务隔离：独立高优先级任务负责 TWAI 收发与 360/ESS/三闪变五闪状态机，
 *      主 loop() 专注 Wi-Fi AP Web 看板与串口调试，确保手机刷网页绝不导致 CAN 丢帧。
 *   2. 严格失效安全（Fail-Safe）：
 *      - 上电默认 GPIO 6 = LOW（继电器释放 -> COM-NC 导通 -> 放行原车 360）。
 *      - CAN 超时、挂 R 挡或关闭总开关时立即放行 360。
 *      - NVS 默认 allowCanTx = false（强制 TWAI_MODE_LISTEN_ONLY），未验证 TX 前绝不发帧。
 *   3. 基于已实测的福特锐际 500 kbps HS-CAN 协议（0x3B2 / 0x38A / 0x38D / 0x171 / 0x167 / 0x262 / 0x202 / 0x3B5）。
 *   4. 车速解析支持网页热配置 + 实时候选帧显示（0x202/0x20C/0x216/0x204/0x416/0x412），
 *      待次日实车采集 20/40 km/h 后即可在网页直接填入公式热生效。
 *
 * 串口调试命令（115200 baud）：
 *   s : 打印实时车辆状态、继电器决策与车速候选帧
 *   a : 继电器切回自动门控模式
 *   0 : 继电器手动强制放行 (LOW / COM-NC导通)
 *   1 : 继电器手动强制屏蔽 (HIGH / COM-NC断开)
 *   h : 打印帮助
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "can_protocol.h"
#include "comfort_blink.h"
#include "config.h"
#include "ess_controller.h"
#include "relay_gate.h"
#include "twai_driver.h"
#include "web_dashboard.h"

namespace {

ConfigManager g_cfgMgr;
AppConfig g_cfg;
FordCanDecoder g_decoder;
TwaiDriver g_twai;
RelayGateController g_relay;
EssController g_ess;
ComfortBlinkController g_comfort;
WebDashboard g_web;

VehicleState g_veh;
TelemetrySnapshot g_sharedSnap;
SemaphoreHandle_t g_mutex = nullptr;

volatile bool g_twaiReconfigPending = false;
volatile bool g_pendingAllowTx      = false;
volatile int8_t g_pendingOverride   = -1;

static void copySnapshotFromControlTask(uint32_t nowMs) {
  TelemetrySnapshot local = {};
  local.uptimeMs          = nowMs;
  local.veh               = g_veh;
  g_twai.getHealth(local.twai);
  g_relay.getStatus(local.relay);
  g_ess.getStatus(local.ess);
  g_comfort.getStatus(local.comfort);

  if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    g_sharedSnap = local;
    xSemaphoreGive(g_mutex);
  }
}

// 高优先级实时 CAN 与状态机控制任务（5 ms 周期，与 Wi-Fi/Web 隔离）
static void canControlTask(void* /*param*/) {
  AppConfig localCfg = {};
  uint32_t lastSnapMs = 0;

  for (;;) {
    uint32_t nowMs = millis();

    // 1. 拉取最新配置副本与待处理控制指令
    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      localCfg = g_cfg;
      xSemaphoreGive(g_mutex);
    }

    if (g_twaiReconfigPending) {
      g_twaiReconfigPending = false;
      g_twai.reconfigureMode(g_pendingAllowTx);
    }

    int8_t ov = g_pendingOverride;
    if (ov >= 0) {
      g_pendingOverride = -1;
      g_relay.setOverride(static_cast<RelayOverrideMode>(ov));
    }

    // 2. 非阻塞批量排空 CAN 接收队列
    twai_message_t msg;
    uint8_t drained = 0;
    while (drained < 64 && g_twai.receive(msg)) {
      drained++;
      g_decoder.decodeFrame(msg, nowMs, localCfg, g_veh);
    }

    // 3. 更新超时、总线健康与三大状态机
    g_decoder.updateTimeouts(nowMs, localCfg, g_veh);
    g_twai.pollHealth(nowMs);
    g_relay.update(nowMs, localCfg, g_veh);
    g_ess.update(nowMs, localCfg, g_veh, g_twai);
    g_comfort.update(nowMs, localCfg, g_veh, g_twai);

    // 4. 每 50 ms 发布一次只读快照给 Web/串口
    if (nowMs - lastSnapMs >= 50) {
      lastSnapMs = nowMs;
      copySnapshotFromControlTask(nowMs);
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ===================== Web 回调桥接 =====================
static void cbGetSnapshot(TelemetrySnapshot& out) {
  if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    out = g_sharedSnap;
    xSemaphoreGive(g_mutex);
  }
}

static void cbGetConfig(AppConfig& out) {
  if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    out = g_cfg;
    xSemaphoreGive(g_mutex);
  }
}

static bool cbApplyConfig(const AppConfig& newCfg) {
  AppConfig sanitized = newCfg;
  g_cfgMgr.clamp(sanitized);

  bool saved = g_cfgMgr.saveToNvs(sanitized);
  if (!saved) {
    return false;
  }

  bool txChanged = false;
  if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    txChanged = (g_cfg.allowCanTx != sanitized.allowCanTx);
    g_cfg     = sanitized;
    xSemaphoreGive(g_mutex);
  }

  if (txChanged) {
    g_pendingAllowTx      = sanitized.allowCanTx;
    g_twaiReconfigPending = true;
  }
  Serial.printf("[CFG] 参数已更新并落盘 NVS | allowCanTx=%d | speedFmt=%u (ID=0x%03X)\n",
                sanitized.allowCanTx ? 1 : 0, sanitized.speedFormat, sanitized.speedCanId);
  return true;
}

static void cbSetOverride(RelayOverrideMode mode) {
  g_pendingOverride = static_cast<int8_t>(mode);
}

static bool cbResetDefaults() {
  AppConfig def = {};
  if (!g_cfgMgr.resetNvs(def)) {
    return false;
  }
  return cbApplyConfig(def);
}

// ===================== 串口调试辅助 =====================
static void printSerialStatus() {
  TelemetrySnapshot s = {};
  cbGetSnapshot(s);

  Serial.println("\n================ 锐际 360 控制器实时状态 ================");
  Serial.printf("CAN: %s | 模式=%s | RX=%lu TX=%lu 错/丢=%lu/%lu 恢复=%lu\n",
                s.veh.canOnline ? "在线" : "离线",
                s.twai.txEnabled ? "NORMAL" : "LISTEN_ONLY",
                static_cast<unsigned long>(s.twai.rxFrames),
                static_cast<unsigned long>(s.twai.txFrames),
                static_cast<unsigned long>(s.twai.busErrors),
                static_cast<unsigned long>(s.twai.rxMissed),
                static_cast<unsigned long>(s.twai.busOffRecoveries));
  Serial.printf("继电器: %s | 原因: %s | 切换=%lu\n",
                s.relay.blocked ? "吸合断开(屏蔽360)" : "释放导通(放行360)",
                s.relay.reason,
                static_cast<unsigned long>(s.relay.switchCount));
  Serial.printf("车辆: 挡位=%s | 转向=%s(闪%u次,%ums) | 刹车=%s(Δ%d/L%u) | 车速=%s(%.1f km/h)\n",
                FordCanDecoder::gearToString(s.veh.gear),
                FordCanDecoder::turnToString(s.veh.turnDir),
                static_cast<unsigned>(s.veh.turnBlinkCount),
                static_cast<unsigned>(s.veh.turnActiveDurationMs),
                s.veh.brakePressed ? "踩下" : "未踩",
                static_cast<int>(s.veh.brakePressureDelta),
                static_cast<unsigned>(s.veh.brakeLevel262),
                s.veh.speedValid ? "有效" : "待标定",
                s.veh.speedKmh);
  Serial.println("--- 车速候选原始帧 ---");
  for (uint8_t i = 0; i < SPEED_CANDIDATE_COUNT; i++) {
    const SpeedCandidateFrame& c = s.veh.speedCandidates[i];
    Serial.printf("  0x%03lX : ", static_cast<unsigned long>(c.id));
    if (!c.seen) {
      Serial.println("(未收到)");
    } else {
      for (uint8_t b = 0; b < c.dlc && b < 8; b++) {
        Serial.printf("%02X ", c.data[b]);
      }
      Serial.println();
    }
  }
  Serial.println("=========================================================\n");
}

static void printSerialHelp() {
  Serial.println("串口调试命令: s=实时状态与车速候选帧 | a=自动门控 | 0=强制放行(LOW) | 1=强制屏蔽(HIGH) | h=帮助");
}

static void pollSerialCommands() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n' || ch == ' ') continue;
    switch (ch) {
      case 's':
      case 'S':
        printSerialStatus();
        break;
      case 'a':
      case 'A':
        cbSetOverride(RELAY_OVERRIDE_AUTO);
        Serial.println("[CMD] 继电器切换为: 自动门控");
        break;
      case '0':
        cbSetOverride(RELAY_OVERRIDE_ALLOW);
        Serial.println("[CMD] 继电器切换为: 强制放行 (LOW / COM-NC导通)");
        break;
      case '1':
        cbSetOverride(RELAY_OVERRIDE_BLOCK);
        Serial.println("[CMD] 继电器切换为: 强制屏蔽 (HIGH / COM-NC断开)");
        break;
      case 'h':
      case 'H':
      case '?':
        printSerialHelp();
        break;
      default:
        break;
    }
  }
}

}  // namespace

void setup() {
  // 1. 第一时间将继电器置为失效安全态（LOW = 释放 = COM-NC导通 = 放行原车360）
  g_relay.init();

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 1200)) {
    delay(10);
  }

  Serial.println("\n=========================================================");
  Serial.println("  福特锐际 360 CAN 智能控制器 — 阶段三正式固件 v1.0");
  Serial.println("=========================================================");

  // 2. 加载 NVS 配置（首次启动自动写入默认安全配置）
  if (!g_cfgMgr.loadFromNvs(g_cfg)) {
    g_cfgMgr.saveToNvs(g_cfg);
    Serial.println("[CFG] 首次启动，已写入默认安全配置至 NVS");
  } else {
    Serial.println("[CFG] 已从 NVS 加载持久化配置");
  }

  // 3. 初始化解码器、状态机与 TWAI（默认强制 LISTEN_ONLY）
  g_decoder.init(g_veh);
  g_ess.init();
  g_comfort.init();
  g_twai.begin(g_cfg.allowCanTx);

  g_mutex = xSemaphoreCreateMutex();
  copySnapshotFromControlTask(millis());

  // 4. 启动本地 Wi-Fi AP 与 Web 看板
  DashboardCallbacks cbs = {};
  cbs.getSnapshot        = cbGetSnapshot;
  cbs.getConfig          = cbGetConfig;
  cbs.applyConfig        = cbApplyConfig;
  cbs.setOverride        = cbSetOverride;
  cbs.resetDefaults      = cbResetDefaults;
  g_web.begin(g_cfg, cbs);

  // 5. 创建独立高优先级 CAN 实时控制任务
  xTaskCreate(canControlTask, "can_ctrl", 4096, nullptr, 2, nullptr);
  printSerialHelp();
}

void loop() {
  g_web.handleClient();
  pollSerialCommands();
  delay(2);  // 让出少量时间片给系统任务，绝不阻塞 CAN 控制任务
}
