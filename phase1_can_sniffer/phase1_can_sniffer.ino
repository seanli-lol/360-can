/*
 * 福特锐际 360 全景智能控制项目 — 阶段一：桌面自检 + 副驾 CAN 只听抓包固件
 *
 * 硬件引脚（严禁随意改动，详见 AGENTS.md）：
 *   - GPIO 4 : SN65HVD230 CTX / TX (TWAI TX)
 *   - GPIO 5 : SN65HVD230 CRX / RX (TWAI RX)
 *   - GPIO 6 : 1路 5V 继电器 IN（跳线帽 H 高电平触发，COM-NC 接棕色线）
 *              LOW  = 继电器释放 -> COM-NC 导通（放行 360 / 失效安全默认）
 *              HIGH = 继电器吸合 -> COM-NC 断开（屏蔽转向灯触发 360）
 *
 * 安全说明：
 *   - 强制工作在 TWAI_MODE_LISTEN_ONLY（纯监听，不发 ACK，不向原车总线发送任何帧）。
 *   - 电脑 USB 调试时，严禁同时接通 12V->5V 降压模块的 5V 输出，避免电源倒灌。
 *   - 串口监视器波特率：115200（工具菜单需开启 USB CDC On Boot: Enabled）。
 *
 * 串口交互命令：
 *   r : 翻转继电器状态（桌面测试吸合/释放咔哒声）
 *   b : 热切换 CAN 波特率（500 kbps -> 125 kbps -> 250 kbps 循环，不重启）
 *   c : 清空 ID 缓存并重新建立 3 秒基线
 *   m : 【字节级一键消噪】屏蔽静止时跳过的所有具体字节（不屏蔽同 ID 下其他静止字节，绝不漏掉刹车/挡位/车速）
 *   u : 取消全部字节消噪屏蔽
 *   s : 打印当前所有已捕获 CAN ID 快照表
 *   h : 显示命令帮助
 */

#include <Arduino.h>
#include <driver/twai.h>

// ===================== 硬件引脚定义 =====================
static constexpr int PIN_CAN_TX = 4;
static constexpr int PIN_CAN_RX = 5;
static constexpr int PIN_RELAY  = 6;

// ===================== 运行参数配置 =====================
static constexpr uint32_t SERIAL_BAUD          = 115200;
static constexpr uint32_t STAT_INTERVAL_MS     = 3000;   // 每 3 秒打印一次 [STAT] 心跳
static constexpr uint32_t BASELINE_DURATION_MS = 3000;   // 收到首帧后等待 3 秒建立基线
static constexpr uint32_t CHG_MIN_INTERVAL_MS  = 120;    // 同一 ID 最小 CHG 打印间隔（防刷屏）
static constexpr uint16_t MAX_TRACKED_IDS      = 512;    // 最多跟踪的唯一 CAN ID 数量（覆盖整条 500k 总线）

// ===================== 波特率档位定义 =====================
struct BaudPreset {
  const char* label;
  uint32_t kbps;
};

static constexpr BaudPreset BAUD_PRESETS[] = {
  {"500 kbps", 500},
  {"125 kbps", 125},
  {"250 kbps", 250},
};
static constexpr uint8_t BAUD_PRESET_COUNT = sizeof(BAUD_PRESETS) / sizeof(BAUD_PRESETS[0]);

// ===================== CAN ID 缓存结构 =====================
struct CanIdEntry {
  uint32_t id;
  bool extd;
  uint8_t dlc;
  uint8_t data[8];
  uint32_t frameCount;
  uint32_t lastSeenMs;
  uint32_t lastPrintMs;
  uint8_t seenChangeMask;  // 记录该 ID 从上次重置以来发生过变化的字节位掩码
  uint8_t mutedByteMask;   // 已消噪屏蔽的字节位掩码（按 m 后仅屏蔽乱跳的字节，同 ID 其他字节仍监控）
};

// ===================== 全局状态变量 =====================
static bool g_relayEngaged = false;       // false = LOW 释放(导通), true = HIGH 吸合(断开)
static uint8_t g_baudIndex = 0;           // 默认 0 -> 500 kbps
static bool g_twaiInstalled = false;

static uint32_t g_totalRxFrames = 0;
static uint32_t g_busRecoveryCount = 0;
static uint32_t g_lastStatMs = 0;

static CanIdEntry g_entries[MAX_TRACKED_IDS];
static uint16_t g_entryCount = 0;
static bool g_tableOverflowWarned = false;

static bool g_baselineStarted = false;
static bool g_baselineReady = false;
static uint32_t g_baselineStartMs = 0;

// ===================== 继电器控制（失效安全） =====================
static void setRelayState(bool engaged) {
  g_relayEngaged = engaged;
  digitalWrite(PIN_RELAY, g_relayEngaged ? HIGH : LOW);
  if (g_relayEngaged) {
    Serial.println("[RELAY] 吸合 (COM-NC 断开) -> 屏蔽 360 转向灯切屏");
  } else {
    Serial.println("[RELAY] 释放 (COM-NC 导通) -> 放行 360 / 失效安全默认");
  }
}

// ===================== 缓存与基线管理 =====================
static void resetCaptureCache(bool announce) {
  g_entryCount = 0;
  g_tableOverflowWarned = false;
  g_baselineStarted = false;
  g_baselineReady = false;
  g_baselineStartMs = 0;
  if (announce) {
    Serial.println("[BASE] 已清空 ID 缓存，收到下一帧后将重新建立 3 秒基线...");
  }
}

static CanIdEntry* findOrCreateEntry(uint32_t id, bool extd, bool& isNew) {
  for (uint16_t i = 0; i < g_entryCount; i++) {
    if (g_entries[i].id == id && g_entries[i].extd == extd) {
      isNew = false;
      return &g_entries[i];
    }
  }
  if (g_entryCount >= MAX_TRACKED_IDS) {
    isNew = false;
    if (!g_tableOverflowWarned) {
      g_tableOverflowWarned = true;
      Serial.printf("[WARN] 唯一 CAN ID 数量已达上限 (%u)，新增 ID 将不加入差值表\n", MAX_TRACKED_IDS);
    }
    return nullptr;
  }
  isNew = true;
  CanIdEntry& e = g_entries[g_entryCount++];
  memset(&e, 0, sizeof(CanIdEntry));
  e.id = id;
  e.extd = extd;
  return &e;
}

// ===================== TWAI 驱动管理（强制只听） =====================
static twai_timing_config_t getTimingConfig(uint8_t idx) {
  switch (idx) {
    case 0: {
      twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
      return t;
    }
    case 1: {
      twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
      return t;
    }
    default: {
      twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
      return t;
    }
  }
}

static void stopAndUninstallTwai() {
  if (!g_twaiInstalled) {
    return;
  }
  twai_stop();
  twai_driver_uninstall();
  g_twaiInstalled = false;
}

static bool initTwaiListenOnly(uint8_t baudIdx) {
  stopAndUninstallTwai();

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      static_cast<gpio_num_t>(PIN_CAN_TX),
      static_cast<gpio_num_t>(PIN_CAN_RX),
      TWAI_MODE_LISTEN_ONLY);
  g_config.rx_queue_len = 128;
  g_config.tx_queue_len = 0;

  twai_timing_config_t t_config = getTimingConfig(baudIdx);
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) {
    Serial.printf("[TWAI] 驱动安装失败 (err=%d)\n", static_cast<int>(err));
    return false;
  }

  err = twai_start();
  if (err != ESP_OK) {
    Serial.printf("[TWAI] 启动失败 (err=%d)\n", static_cast<int>(err));
    twai_driver_uninstall();
    return false;
  }

  g_twaiInstalled = true;
  g_baudIndex = baudIdx;
  g_totalRxFrames = 0;
  resetCaptureCache(false);

  Serial.printf("[TWAI] 已启动 | 模式=TWAI_MODE_LISTEN_ONLY | 波特率=%s | TX=GPIO%d RX=GPIO%d\n",
                BAUD_PRESETS[g_baudIndex].label, PIN_CAN_TX, PIN_CAN_RX);
  return true;
}

static void checkTwaiHealth() {
  if (!g_twaiInstalled) {
    return;
  }
  twai_status_info_t status;
  if (twai_get_status_info(&status) != ESP_OK) {
    return;
  }
  if (status.state == TWAI_STATE_BUS_OFF || status.state == TWAI_STATE_STOPPED) {
    g_busRecoveryCount++;
    Serial.printf("[TWAI] 检测到总线异常 (state=%d)，正在执行自动恢复 (第 %lu 次)...\n",
                  static_cast<int>(status.state), static_cast<unsigned long>(g_busRecoveryCount));
    if (status.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
    }
    initTwaiListenOnly(g_baudIndex);
  }
}

// ===================== 格式化打印工具 =====================
static void printFrameLine(const char* tag,
                           uint32_t nowMs,
                           uint32_t id,
                           bool extd,
                           uint8_t dlc,
                           const uint8_t* data,
                           uint8_t diffMask) {
  if (extd) {
    Serial.printf("[%s] %8lu ms | ID=0x%08lX(EXT) | DLC=%u |",
                  tag, static_cast<unsigned long>(nowMs), static_cast<unsigned long>(id), dlc);
  } else {
    Serial.printf("[%s] %8lu ms | ID=0x%03lX      | DLC=%u |",
                  tag, static_cast<unsigned long>(nowMs), static_cast<unsigned long>(id), dlc);
  }

  uint8_t len = (dlc > 8) ? 8 : dlc;
  for (uint8_t i = 0; i < len; i++) {
    if (diffMask & (1U << i)) {
      Serial.printf(" [%02X]", data[i]);
    } else {
      Serial.printf("  %02X ", data[i]);
    }
  }
  Serial.println();
}

static void printStatHeartbeat() {
  twai_status_info_t status;
  memset(&status, 0, sizeof(status));
  if (g_twaiInstalled) {
    twai_get_status_info(&status);
  }

  uint16_t maskedIds = 0;
  for (uint16_t i = 0; i < g_entryCount; i++) {
    if (g_entries[i].mutedByteMask != 0) {
      maskedIds++;
    }
  }

  Serial.printf(
      "[STAT] 波特率=%s | 累计收帧=%lu | 唯一ID=%u(已消噪ID=%u) | 总线错/丢帧=%lu/%lu | 恢复=%lu | 继电器=%s\n",
      BAUD_PRESETS[g_baudIndex].label,
      static_cast<unsigned long>(g_totalRxFrames),
      g_entryCount,
      maskedIds,
      static_cast<unsigned long>(status.bus_error_count),
      static_cast<unsigned long>(status.rx_missed_count),
      static_cast<unsigned long>(g_busRecoveryCount),
      g_relayEngaged ? "吸合(COM-NC断开)" : "释放(COM-NC导通)");
}

static void printSnapshotTable() {
  Serial.printf("\n========== 已捕获 CAN ID 快照 (波特率=%s, 共 %u 个 ID) ==========\n",
                BAUD_PRESETS[g_baudIndex].label, g_entryCount);
  if (g_entryCount == 0) {
    Serial.println("(暂无数据，若上车后持续为 0，可输入 b 切换波特率或检查 CANH/CANL 接线)");
  }
  for (uint16_t i = 0; i < g_entryCount; i++) {
    const CanIdEntry& e = g_entries[i];
    if (e.extd) {
      Serial.printf("0x%08lX(EXT) | cnt=%6lu | DLC=%u | mask=%02X |",
                    static_cast<unsigned long>(e.id),
                    static_cast<unsigned long>(e.frameCount),
                    e.dlc,
                    e.mutedByteMask);
    } else {
      Serial.printf("0x%03lX          | cnt=%6lu | DLC=%u | mask=%02X |",
                    static_cast<unsigned long>(e.id),
                    static_cast<unsigned long>(e.frameCount),
                    e.dlc,
                    e.mutedByteMask);
    }
    uint8_t len = (e.dlc > 8) ? 8 : e.dlc;
    for (uint8_t b = 0; b < len; b++) {
      Serial.printf(" %02X", e.data[b]);
    }
    Serial.println();
  }
  Serial.println("==================================================================\n");
}

static void muteNoisyIds() {
  uint16_t touchedIds = 0;
  uint16_t newlyMaskedBytes = 0;
  for (uint16_t i = 0; i < g_entryCount; i++) {
    uint8_t added = g_entries[i].seenChangeMask & static_cast<uint8_t>(~g_entries[i].mutedByteMask);
    if (added != 0) {
      g_entries[i].mutedByteMask |= added;
      touchedIds++;
      for (uint8_t b = 0; b < 8; b++) {
        if (added & (1U << b)) {
          newlyMaskedBytes++;
        }
      }
    }
    g_entries[i].seenChangeMask = 0;
  }
  Serial.printf("[FILTER] 字节级消噪完成：新增屏蔽 %u 个 ID 共 %u 个跳动字节（同 ID 其他静止字节仍监控；输入 u 恢复）\n",
                touchedIds, newlyMaskedBytes);
}

static void unmuteAllIds() {
  for (uint16_t i = 0; i < g_entryCount; i++) {
    g_entries[i].mutedByteMask = 0;
    g_entries[i].seenChangeMask = 0;
  }
  Serial.println("[FILTER] 已取消全部字节级消噪屏蔽");
}

static void printHelp() {
  Serial.println("\n---------------- 阶段一串口指令帮助 ----------------");
  Serial.println("  r : 翻转继电器状态 (释放 COM-NC导通 <-> 吸合 COM-NC断开)");
  Serial.println("  b : 热切换 CAN 波特率 (500k -> 125k -> 250k 循环)");
  Serial.println("  c : 清空缓存并重新建立 3 秒基线");
  Serial.println("  m : 字节级一键消噪（屏蔽静止时乱跳的字节，绝不漏掉同 ID 刹车/挡位）");
  Serial.println("  u : 取消全部字节消噪屏蔽");
  Serial.println("  s : 打印当前已捕获的所有 CAN ID 快照表");
  Serial.println("  h : 显示本帮助信息");
  Serial.println("----------------------------------------------------\n");
}

// ===================== CAN 帧接收与差值处理 =====================
static void pollCanMessages(uint32_t nowMs) {
  if (!g_twaiInstalled) {
    return;
  }

  // 检查基线是否建立完成
  if (g_baselineStarted && !g_baselineReady && (nowMs - g_baselineStartMs >= BASELINE_DURATION_MS)) {
    g_baselineReady = true;
    Serial.printf("[BASE] 基线建立完成（已记录 %u 个 ID），开始监控 CHG 变化帧（[XX] 表示变化字节）...\n",
                  g_entryCount);
  }

  // 每次 loop 最多处理 32 帧，避免串口打印过久阻塞其他任务
  twai_message_t msg;
  uint8_t processed = 0;
  while (processed < 32 && twai_receive(&msg, 0) == ESP_OK) {
    processed++;
    g_totalRxFrames++;

    if (!g_baselineStarted) {
      g_baselineStarted = true;
      g_baselineStartMs = nowMs;
      Serial.println("[BASE] 收到首帧 CAN 数据，正在静默建立 3 秒基线...");
    }

    if (msg.rtr) {
      continue;  // 忽略远程帧
    }

    uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
    bool isNew = false;
    CanIdEntry* entry = findOrCreateEntry(msg.identifier, msg.extd != 0, isNew);
    if (entry == nullptr) {
      continue;
    }

    entry->frameCount++;
    entry->lastSeenMs = nowMs;

    if (isNew) {
      entry->dlc = dlc;
      memcpy(entry->data, msg.data, dlc);
      entry->seenChangeMask = 0;
      entry->mutedByteMask = 0;
      entry->lastPrintMs = nowMs;
      if (g_baselineReady) {
        printFrameLine("NEW", nowMs, entry->id, entry->extd, dlc, msg.data, 0xFF);
      }
      continue;
    }

    // 计算变化字节掩码
    uint8_t diffMask = 0;
    bool dlcChanged = (entry->dlc != dlc);
    uint8_t compareLen = (dlc > entry->dlc) ? dlc : entry->dlc;
    for (uint8_t i = 0; i < compareLen; i++) {
      uint8_t oldByte = (i < entry->dlc) ? entry->data[i] : 0;
      uint8_t newByte = (i < dlc) ? msg.data[i] : 0;
      if (oldByte != newByte) {
        diffMask |= (1U << i);
      }
    }

    if (diffMask != 0 || dlcChanged) {
      entry->seenChangeMask |= diffMask;
      entry->dlc = dlc;
      memcpy(entry->data, msg.data, dlc);

      // 仅对未被字节级屏蔽的位触发 CHG 打印
      uint8_t activeDiff = diffMask & static_cast<uint8_t>(~entry->mutedByteMask);
      if (g_baselineReady && (activeDiff != 0 || dlcChanged) &&
          (nowMs - entry->lastPrintMs >= CHG_MIN_INTERVAL_MS)) {
        entry->lastPrintMs = nowMs;
        printFrameLine("CHG", nowMs, entry->id, entry->extd, dlc, msg.data, activeDiff);
      }
    }
  }
}

// ===================== 串口指令解析（非阻塞） =====================
static void pollSerialCommands() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n' || ch == ' ') {
      continue;
    }
    switch (ch) {
      case 'r':
      case 'R':
        setRelayState(!g_relayEngaged);
        break;
      case 'b':
      case 'B': {
        uint8_t nextIdx = (g_baudIndex + 1) % BAUD_PRESET_COUNT;
        Serial.printf("[CMD] 热切换 CAN 波特率 -> %s\n", BAUD_PRESETS[nextIdx].label);
        initTwaiListenOnly(nextIdx);
        break;
      }
      case 'c':
      case 'C':
        resetCaptureCache(true);
        break;
      case 'm':
      case 'M':
        muteNoisyIds();
        break;
      case 'u':
      case 'U':
        unmuteAllIds();
        break;
      case 's':
      case 'S':
        printSnapshotTable();
        break;
      case 'h':
      case 'H':
      case '?':
        printHelp();
        break;
      default:
        Serial.printf("[CMD] 未知指令 '%c'，输入 h 查看帮助\n", ch);
        break;
    }
  }
}

// ===================== Arduino 主入口 =====================
void setup() {
  // 1. 优先配置继电器为失效安全状态（LOW = 释放 = COM-NC 导通）
  digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_RELAY, OUTPUT);

  // 2. 初始化原生 USB CDC 串口（最多等待 1.5 秒让串口监视器就绪）
  Serial.begin(SERIAL_BAUD);
  uint32_t waitStart = millis();
  while (!Serial && (millis() - waitStart < 1500)) {
    delay(10);
  }

  Serial.println();
  Serial.println("====================================================");
  Serial.println("  福特锐际 360 CAN 项目 — 阶段一：自检与只听抓包固件");
  Serial.println("====================================================");
  setRelayState(false);

  // 3. 启动 TWAI 纯监听模式（默认 500 kbps）
  initTwaiListenOnly(0);
  printHelp();

  g_lastStatMs = millis();
  printStatHeartbeat();
}

void loop() {
  uint32_t nowMs = millis();

  pollSerialCommands();
  pollCanMessages(nowMs);

  if (nowMs - g_lastStatMs >= STAT_INTERVAL_MS) {
    g_lastStatMs = nowMs;
    checkTwaiHealth();
    printStatHeartbeat();
  }
}
