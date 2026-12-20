#pragma once

#include <Arduino.h>
#include <WebServer.h>

#include "can_protocol.h"
#include "comfort_blink.h"
#include "config.h"
#include "ess_controller.h"
#include "relay_gate.h"
#include "twai_driver.h"

struct TelemetrySnapshot {
  uint32_t uptimeMs;
  VehicleState veh;
  TwaiHealth twai;
  RelayGateStatus relay;
  EssStatus ess;
  ComfortBlinkStatus comfort;
};

struct DashboardCallbacks {
  void (*getSnapshot)(TelemetrySnapshot& out);
  void (*getConfig)(AppConfig& out);
  bool (*applyConfig)(const AppConfig& newCfg);
  void (*setOverride)(RelayOverrideMode mode);
  bool (*resetDefaults)();
};

class WebDashboard {
 public:
  bool begin(const AppConfig& cfg, const DashboardCallbacks& cbs);
  void handleClient();

 private:
  void handleRoot();
  void handleApiStatus();
  void handleApiConfigGet();
  void handleApiConfigPost();
  void handleApiOverridePost();
  void handleApiResetPost();

  WebServer m_server{80};
  DashboardCallbacks m_cbs = {};
};
