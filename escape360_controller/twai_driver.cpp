#include "twai_driver.h"

#include <cstring>

bool TwaiDriver::begin(bool allowTx) {
  stop();

  // 安全底线：未开启 allowTx 时强制使用 TWAI_MODE_LISTEN_ONLY
  twai_mode_t mode = allowTx ? TWAI_MODE_NORMAL : TWAI_MODE_LISTEN_ONLY;

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      static_cast<gpio_num_t>(Pins::CAN_TX),
      static_cast<gpio_num_t>(Pins::CAN_RX),
      mode);
  g_config.rx_queue_len = 128;
  g_config.tx_queue_len = allowTx ? 16 : 0;

  // 福特锐际副驾 360 总线已实测确认为 500 kbps HS-CAN
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) {
    Serial.printf("[TWAI] 驱动安装失败 (err=%d)\n", static_cast<int>(err));
    return false;
  }

  err = twai_start();
  if (err != ESP_OK) {
    Serial.printf("[TWAI] 驱动启动失败 (err=%d)\n", static_cast<int>(err));
    twai_driver_uninstall();
    return false;
  }

  m_health.installed = true;
  m_health.txEnabled = allowTx;
  Serial.printf("[TWAI] 已启动 | 500 kbps | 模式=%s\n",
                allowTx ? "NORMAL(允许TX)" : "LISTEN_ONLY(只听安全模式)");
  return true;
}

void TwaiDriver::stop() {
  if (!m_health.installed) {
    return;
  }
  twai_stop();
  twai_driver_uninstall();
  m_health.installed = false;
  m_health.txEnabled = false;
}

bool TwaiDriver::reconfigureMode(bool allowTx) {
  if (m_health.installed && m_health.txEnabled == allowTx) {
    return true;
  }
  return begin(allowTx);
}

bool TwaiDriver::receive(twai_message_t& msg) {
  if (!m_health.installed) {
    return false;
  }
  if (twai_receive(&msg, 0) == ESP_OK) {
    m_health.rxFrames++;
    return true;
  }
  return false;
}

bool TwaiDriver::transmit(const twai_message_t& msg) {
  // 强制二次门禁：非 NORMAL 模式严禁发送任何帧
  if (!m_health.installed || !m_health.txEnabled) {
    return false;
  }
  if (twai_transmit(&msg, pdMS_TO_TICKS(5)) == ESP_OK) {
    m_health.txFrames++;
    return true;
  }
  m_health.txErrors++;
  return false;
}

void TwaiDriver::pollHealth(uint32_t nowMs) {
  if (!m_health.installed || (nowMs - m_lastHealthPollMs < 500)) {
    return;
  }
  m_lastHealthPollMs = nowMs;

  twai_status_info_t st;
  memset(&st, 0, sizeof(st));
  if (twai_get_status_info(&st) != ESP_OK) {
    return;
  }

  m_health.driverState = static_cast<int>(st.state);
  m_health.busErrors   = st.bus_error_count;
  m_health.rxMissed    = st.rx_missed_count;

  if (st.state == TWAI_STATE_BUS_OFF || st.state == TWAI_STATE_STOPPED) {
    m_health.busOffRecoveries++;
    Serial.printf("[TWAI] 检测到总线异常 (state=%d)，执行自动恢复 (第 %lu 次)...\n",
                  static_cast<int>(st.state),
                  static_cast<unsigned long>(m_health.busOffRecoveries));
    if (st.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
    }
    begin(m_health.txEnabled);
  }
}

void TwaiDriver::getHealth(TwaiHealth& out) const {
  out = m_health;
}
