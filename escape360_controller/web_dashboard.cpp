#include "web_dashboard.h"

#include <WiFi.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>锐际 360 CAN 智能控屏看板</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--bd:#2b3340;--txt:#e6edf3;--sub:#8b949e;--ok:#2ea043;--warn:#d29922;--bad:#f85149;--acc:#58a6ff;}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--txt);font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;padding:12px;max-width:720px;margin:0 auto}
h1{font-size:18px;margin-bottom:4px;display:flex;align-items:center;justify-content:space-between}
.sub{color:var(--sub);font-size:12px;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;margin-bottom:12px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:12px;margin-bottom:12px}
.grid .card{margin-bottom:0}
.k{font-size:12px;color:var(--sub)}
.v{font-size:20px;font-weight:700;margin-top:2px}
.v.sm{font-size:14px;font-weight:600}
.pill{display:inline-block;padding:2px 8px;border-radius:99px;font-size:11px;font-weight:600}
.ok{background:rgba(46,160,67,.2);color:#56d364}
.warn{background:rgba(210,153,34,.2);color:#e3b341}
.bad{background:rgba(248,81,73,.2);color:#ff7b72}
.acc{background:rgba(88,166,255,.2);color:#79c0ff}
.bar{height:8px;background:#21262d;border-radius:4px;overflow:hidden;margin-top:6px}
.bar>i{display:block;height:100%;background:var(--acc);width:0%;transition:width .15s}
.btnrow{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
button{flex:1;min-width:90px;padding:9px 10px;border-radius:8px;border:1px solid var(--bd);background:#21262d;color:var(--txt);font-weight:600;cursor:pointer;font-size:13px}
button.primary{background:#1f6feb;border-color:#388bfd}
button.danger{background:#6e1f22;border-color:#f85149}
button.active{outline:2px solid var(--acc)}
h2{font-size:15px;margin-bottom:10px;border-left:3px solid var(--acc);padding-left:8px}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:7px 0;border-bottom:1px solid #21262d}
.row:last-child{border-bottom:none}
label{font-size:13px;color:var(--txt)}
input[type=number],input[type=text],select{background:#0d1117;color:var(--txt);border:1px solid var(--bd);border-radius:6px;padding:6px 8px;width:128px;font-size:13px}
input[type=checkbox]{width:18px;height:18px;accent-color:var(--acc)}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12px}
table{width:100%;border-collapse:collapse;font-size:12px}
td,th{text-align:left;padding:5px 4px;border-bottom:1px solid #21262d}
th{color:var(--sub)}
.warnbox{background:rgba(248,81,73,.12);border:1px solid rgba(248,81,73,.4);border-radius:8px;padding:8px 10px;font-size:12px;color:#ffa198;margin-bottom:8px}
#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:#1f6feb;color:#fff;padding:8px 16px;border-radius:8px;font-size:13px;display:none;z-index:99}
</style>
</head>
<body>
<h1>福特锐际 360 CAN 控制台 <span id="canBadge" class="pill warn">连接中</span></h1>
<div class="sub">ESP32-C3 本地热点 192.168.4.1 · 运行 <span id="uptime">0</span>s · 硬件极性: LOW=导通放行 / HIGH=断开屏蔽</div>

<div class="grid">
  <div class="card">
    <div class="k">360 棕色线继电器</div>
    <div class="v" id="relayState">--</div>
    <div class="k" id="relayReason" style="margin-top:4px">--</div>
  </div>
  <div class="card">
    <div class="k">实时车速 / 挡位</div>
    <div class="v"><span id="speedVal">待标定</span> <span id="gearVal" class="pill acc">?</span></div>
    <div class="k" id="speedHint" style="margin-top:4px">--</div>
  </div>
  <div class="card">
    <div class="k">转向灯 / 双闪</div>
    <div class="v sm" id="turnState">--</div>
    <div class="k" id="turnMeta" style="margin-top:4px">--</div>
  </div>
  <div class="card">
    <div class="k">刹车深度 (0x167 / 0x262)</div>
    <div class="v sm" id="brakeState">--</div>
    <div class="bar"><i id="brakeBar"></i></div>
  </div>
  <div class="card">
    <div class="k">ESS 急刹警示 / 三闪变五闪</div>
    <div class="v sm" id="essState">--</div>
    <div class="k" id="comfortState" style="margin-top:4px">--</div>
  </div>
  <div class="card">
    <div class="k">CAN 总线健康 (500 kbps)</div>
    <div class="v sm" id="twaiMode">--</div>
    <div class="k mono" id="twaiStats" style="margin-top:4px">--</div>
  </div>
</div>

<div class="card">
  <h2>继电器调试覆盖 & 胎压参考 (0x3B5)</h2>
  <div class="btnrow">
    <button id="btnAuto" onclick="setOv(0)">自动门控</button>
    <button id="btnAllow" onclick="setOv(1)">强制放行(LOW)</button>
    <button id="btnBlock" onclick="setOv(2)">强制屏蔽(HIGH)</button>
  </div>
  <div class="k mono" id="tpmsLine" style="margin-top:10px">四轮胎压: 等待 0x3B5...</div>
</div>

<div class="card">
  <h2>明日车速标定实时候选帧 (0 / 20 / 40 km/h 核对用)</h2>
  <table class="mono">
    <thead><tr><th>CAN ID</th><th>最新 8 字节 (Hex)</th></tr></thead>
    <tbody id="candBody"><tr><td colspan="2">等待 CAN 数据...</td></tr></tbody>
  </table>
</div>

<form id="cfgForm" class="card" onsubmit="saveCfg(event)">
  <h2>NVS 参数热更新（保存立即生效并落盘）</h2>

  <div class="row"><label>360 智能门控总开关</label><input type="checkbox" id="relayMasterEnable"></div>
  <div class="row"><label>门控策略</label>
    <select id="blinkPolicy">
      <option value="1">行车常态屏蔽(低速重拨放行)</option>
      <option value="0">仅按车速滞回放行/屏蔽</option>
    </select>
  </div>
  <div class="row"><label>高速屏蔽阈值 (km/h)</label><input type="number" step="0.5" id="speedBlockKmh"></div>
  <div class="row"><label>低速恢复阈值 (km/h)</label><input type="number" step="0.5" id="speedAllowKmh"></div>
  <div class="row"><label>车速防抖连续帧数</label><input type="number" id="speedDebounceCount"></div>
  <div class="row"><label>继电器最小保持时间 (ms)</label><input type="number" id="relayMinHoldMs"></div>
  <div class="row"><label>重闪确认最少次数 (轻闪=3)</label><input type="number" id="hardTurnMinBlinks"></div>
  <div class="row"><label>重闪兜底判定时长 (ms)</label><input type="number" id="hardTurnConfirmMs"></div>
  <div class="row"><label>重闪回正尾延放行 (ms)</label><input type="number" id="turnReleaseHoldMs"></div>
  <div class="row"><label>P 挡驻车始终放行 360</label><input type="checkbox" id="allowInParkGear"></div>
  <div class="row"><label>实验性：0x38A 0秒瞬时识别重拨</label><input type="checkbox" id="fastHardTurnBy38A"></div>
  <div class="row"><label>双闪期间保持屏蔽 360</label><input type="checkbox" id="blockOnHazard"></div>
  <div class="row"><label>CAN 失联兜底超时 (ms)</label><input type="number" id="canTimeoutMs"></div>

  <h2 style="margin-top:14px">车速报文解析配置（标定后热生效）</h2>
  <div class="row"><label>解析格式</label>
    <select id="speedFormat">
      <option value="0">未标定(暂不启用车速)</option>
      <option value="1">uint16 大端 (BE)</option>
      <option value="2">uint16 小端 (LE)</option>
      <option value="3">uint8 单字节</option>
    </select>
  </div>
  <div class="row"><label>车速 CAN ID (十六进制)</label><input type="text" id="speedCanIdHex" placeholder="202"></div>
  <div class="row"><label>起始字节偏移 (0~7)</label><input type="number" id="speedByteOffset"></div>
  <div class="row"><label>换算系数 (km/h per raw)</label><input type="number" step="0.0001" id="speedScale"></div>
  <div class="row"><label>偏移量 (offset)</label><input type="number" step="0.1" id="speedOffset"></div>

  <h2 style="margin-top:14px">ESS 急刹警示 & 三闪变五闪</h2>
  <div class="row"><label>ESS 状态机总开关</label><input type="checkbox" id="essEnable"></div>
  <div class="row"><label>ESS 最低触发车速 (km/h)</label><input type="number" step="1" id="essMinSpeedKmh"></div>
  <div class="row"><label>ESS 减速度阈值 (m/s²)</label><input type="number" step="0.5" id="essDecelThresholdMs2"></div>
  <div class="row"><label>ESS 刹车压力增量阈值</label><input type="number" id="essBrakeMinRaw"></div>
  <div class="row"><label>ESS 松刹后保持 (ms)</label><input type="number" id="essHoldReleaseMs"></div>

  <div class="warnbox" style="margin-top:10px">
    <b>CAN 写入安全保险：</b>在未完成副驾总线 TX 注入实车验证前，请保持下方总保险关闭（系统强制只听 LISTEN_ONLY，绝不向原车发送任何报文）。
  </div>
  <div class="row"><label>允许 CAN 总线 TX 写入（总保险）</label><input type="checkbox" id="allowCanTx"></div>
  <div class="row"><label>ESS 启用 CAN 双闪发送</label><input type="checkbox" id="essUseCanTx"></div>
  <div class="row"><label>启用一拨三闪变五闪</label><input type="checkbox" id="comfortBlinkEnable"></div>
  <div class="row"><label>三闪变五闪冷却锁 (ms)</label><input type="number" id="comfortCooldownMs"></div>

  <div class="btnrow" style="margin-top:14px">
    <button type="submit" class="primary">保存并热生效 (NVS)</button>
    <button type="button" class="danger" onclick="resetDef()">恢复出厂默认</button>
  </div>
</form>

<div id="toast">已保存</div>
<script>
const $=id=>document.getElementById(id);
function toast(msg,err){const t=$('toast');t.textContent=msg;t.style.background=err?'#da3633':'#1f6feb';t.style.display='block';setTimeout(()=>t.style.display='none',2200);}
async function loadCfg(){
  const r=await fetch('/api/config');const c=await r.json();
  ['relayMasterEnable','allowInParkGear','fastHardTurnBy38A','blockOnHazard','essEnable','allowCanTx','essUseCanTx','comfortBlinkEnable'].forEach(k=>$(k).checked=!!c[k]);
  ['blinkPolicy','speedBlockKmh','speedAllowKmh','speedDebounceCount','relayMinHoldMs','hardTurnMinBlinks','hardTurnConfirmMs','turnReleaseHoldMs','canTimeoutMs','speedFormat','speedByteOffset','speedScale','speedOffset','essMinSpeedKmh','essDecelThresholdMs2','essBrakeMinRaw','essHoldReleaseMs','comfortCooldownMs'].forEach(k=>$(k).value=c[k]);
  $('speedCanIdHex').value=c.speedCanId.toString(16).toUpperCase().padStart(3,'0');
}
async function saveCfg(e){
  e.preventDefault();
  const p=new URLSearchParams();
  ['relayMasterEnable','allowInParkGear','fastHardTurnBy38A','blockOnHazard','essEnable','allowCanTx','essUseCanTx','comfortBlinkEnable'].forEach(k=>p.set(k,$(k).checked?'1':'0'));
  ['blinkPolicy','speedBlockKmh','speedAllowKmh','speedDebounceCount','relayMinHoldMs','hardTurnMinBlinks','hardTurnConfirmMs','turnReleaseHoldMs','canTimeoutMs','speedFormat','speedByteOffset','speedScale','speedOffset','essMinSpeedKmh','essDecelThresholdMs2','essBrakeMinRaw','essHoldReleaseMs','comfortCooldownMs'].forEach(k=>p.set(k,$(k).value));
  const idVal=parseInt($('speedCanIdHex').value.replace(/^0x/i,''),16);
  p.set('speedCanId',isNaN(idVal)?'514':String(idVal));
  const r=await fetch('/api/config',{method:'POST',body:p});
  if(r.ok){toast('配置已写入 NVS 并立即生效');loadCfg();}else{toast('保存失败',true);}
}
async function setOv(m){
  const p=new URLSearchParams();p.set('mode',String(m));
  const r=await fetch('/api/override',{method:'POST',body:p});
  if(r.ok)toast('已切换继电器模式');
}
async function resetDef(){
  if(!confirm('确定恢复出厂默认配置（并切回只听模式）？'))return;
  const r=await fetch('/api/reset',{method:'POST'});
  if(r.ok){toast('已恢复默认配置');loadCfg();}
}
async function poll(){
  try{
    const r=await fetch('/api/status');const s=await r.json();
    $('uptime').textContent=Math.floor(s.uptimeMs/1000);
    const cb=$('canBadge');
    cb.textContent=s.canOnline?'CAN 在线':'CAN 离线';
    cb.className='pill '+(s.canOnline?'ok':'bad');
    $('relayState').innerHTML=s.relayBlocked?'<span style="color:#ff7b72">断开屏蔽 (HIGH)</span>':'<span style="color:#56d364">导通放行 (LOW)</span>';
    $('relayReason').textContent=s.relayReason+' · 切换 '+s.relaySwitchCnt+' 次';
    ['btnAuto','btnAllow','btnBlock'].forEach((b,i)=>$(b).classList.toggle('active',s.relayOverride===i));
    $('gearVal').textContent=s.gear+' 挡';
    $('speedVal').textContent=s.speedValid?(s.speedKmh.toFixed(1)+' km/h'):'待标定';
    $('speedHint').textContent=s.speedValid?(s.highSpeedLatched?'高速段(屏蔽区)':'低速段(可放行)'):'待明日 20/40 km/h 标定';
    $('turnState').textContent=s.turnDir+(s.hardTurn?' [确认重拨]':'');
    $('turnMeta').textContent='已闪 '+s.turnBlinkCnt+' 次 · 持续 '+s.turnDurMs+' ms · 38A_B2=0x'+s.b38a2;
    $('brakeState').textContent=(s.brakePressed?'踩下':'未踩')+' · Δ'+s.brakeDelta+' / L'+s.brakeLvl;
    const bp=Math.max(0,Math.min(100,s.brakeDelta));
    $('brakeBar').style.width=bp+'%';
    $('essState').textContent='ESS: '+s.essState+' ('+s.essDecel.toFixed(1)+' m/s²)';
    $('comfortState').textContent='三闪变五闪: '+s.comfortState+' · 累计 '+s.comfortCnt+' 次';
    $('twaiMode').innerHTML=s.txEnabled?'<span style="color:#e3b341">NORMAL (TX开)</span>':'<span style="color:#56d364">LISTEN_ONLY (安全)</span>';
    $('twaiStats').textContent='RX:'+s.rxFrames+' TX:'+s.txFrames+' 错/丢:'+s.busErrors+'/'+s.rxMissed+' 恢复:'+s.recoveries;
    $('tpmsLine').textContent=s.tpmsValid?('四轮胎压 (bar): '+s.tpms.map(x=>(x/100).toFixed(2)).join(' / ')):'四轮胎压: 等待 0x3B5...';
    $('candBody').innerHTML=s.cands.map(c=>'<tr><td>0x'+c.id+'</td><td>'+(c.seen?c.hex:'(未收到)')+'</td></tr>').join('');
  }catch(e){}
}
loadCfg();poll();setInterval(poll,450);
</script>
</body>
</html>
)rawliteral";

static String escapeJsonStr(const char* src) {
  String out;
  if (!src) return out;
  for (size_t i = 0; src[i] != '\0'; i++) {
    char c = src[i];
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out;
}

}  // namespace

bool WebDashboard::begin(const AppConfig& cfg, const DashboardCallbacks& cbs) {
  m_cbs = cbs;

  WiFi.persistent(false);
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  // ESP32-C3 SuperMini 陶瓷天线通病修复：
  // 默认 19.5dBm 满功率会导致射频自干扰/供电跌落使手机搜不到热点，降至 8.5dBm 后信号立刻稳定可见
  WiFi.setTxPower(WIFI_POWER_8_5dBm);

  IPAddress localIp(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(localIp, gateway, subnet);

  bool ok = WiFi.softAP(cfg.apSsid, cfg.apPass, 6, 0, 4);
  if (!ok) {
    Serial.println("[WIFI] 本地热点启动失败");
    return false;
  }
  // 部分 ESP-IDF 版本启动 AP 后会重置发射功率，启动后再锁定一次 8.5dBm
  WiFi.setTxPower(WIFI_POWER_8_5dBm);

  IPAddress ip = WiFi.softAPIP();
  Serial.printf("[WIFI] 本地热点已启动 | SSID=%s | 密码=%s | 信道=6 | 功率=8.5dBm | 地址=http://%s\n",
                cfg.apSsid, cfg.apPass, ip.toString().c_str());

  m_server.on("/", HTTP_GET, [this]() { handleRoot(); });
  m_server.on("/api/status", HTTP_GET, [this]() { handleApiStatus(); });
  m_server.on("/api/config", HTTP_GET, [this]() { handleApiConfigGet(); });
  m_server.on("/api/config", HTTP_POST, [this]() { handleApiConfigPost(); });
  m_server.on("/api/override", HTTP_POST, [this]() { handleApiOverridePost(); });
  m_server.on("/api/reset", HTTP_POST, [this]() { handleApiResetPost(); });
  m_server.begin();
  return true;
}

void WebDashboard::handleClient() {
  m_server.handleClient();
}

void WebDashboard::handleRoot() {
  m_server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void WebDashboard::handleApiStatus() {
  TelemetrySnapshot s = {};
  if (m_cbs.getSnapshot) {
    m_cbs.getSnapshot(s);
  }

  String json;
  json.reserve(1024);
  char buf[160];

  json += "{";
  snprintf(buf, sizeof(buf), "\"uptimeMs\":%lu,\"canOnline\":%s,",
           static_cast<unsigned long>(s.uptimeMs), s.veh.canOnline ? "true" : "false");
  json += buf;

  snprintf(buf, sizeof(buf), "\"relayBlocked\":%s,\"relayOverride\":%u,\"relaySwitchCnt\":%lu,",
           s.relay.blocked ? "true" : "false",
           static_cast<unsigned>(s.relay.overrideMode),
           static_cast<unsigned long>(s.relay.switchCount));
  json += buf;

  json += "\"relayReason\":\"";
  json += escapeJsonStr(s.relay.reason);
  json += "\",";

  snprintf(buf, sizeof(buf), "\"highSpeedLatched\":%s,\"hardTurn\":%s,",
           s.relay.highSpeedLatched ? "true" : "false",
           s.relay.hardTurnDetected ? "true" : "false");
  json += buf;

  snprintf(buf, sizeof(buf), "\"gear\":\"%s\",\"speedValid\":%s,\"speedKmh\":%.2f,",
           FordCanDecoder::gearToString(s.veh.gear),
           s.veh.speedValid ? "true" : "false",
           s.veh.speedKmh);
  json += buf;

  snprintf(buf, sizeof(buf), "\"turnDir\":\"%s\",\"turnBlinkCnt\":%u,\"turnDurMs\":%u,\"b38a2\":\"%02X\",",
           FordCanDecoder::turnToString(s.veh.turnDir),
           static_cast<unsigned>(s.veh.turnBlinkCount),
           static_cast<unsigned>(s.veh.turnActiveDurationMs),
           static_cast<unsigned>(s.veh.body38AByte2AtStart));
  json += buf;

  snprintf(buf, sizeof(buf), "\"brakePressed\":%s,\"brakeDelta\":%d,\"brakeLvl\":%u,",
           s.veh.brakePressed ? "true" : "false",
           static_cast<int>(s.veh.brakePressureDelta),
           static_cast<unsigned>(s.veh.brakeLevel262));
  json += buf;

  snprintf(buf, sizeof(buf), "\"essState\":\"%s\",\"essDecel\":%.2f,\"comfortState\":\"%s\",\"comfortCnt\":%lu,",
           EssController::stateToString(s.ess.state),
           s.ess.decelMs2,
           ComfortBlinkController::stateToString(s.comfort.state),
           static_cast<unsigned long>(s.comfort.extendCount));
  json += buf;

  snprintf(buf, sizeof(buf),
           "\"txEnabled\":%s,\"rxFrames\":%lu,\"txFrames\":%lu,\"busErrors\":%lu,\"rxMissed\":%lu,\"recoveries\":%lu,",
           s.twai.txEnabled ? "true" : "false",
           static_cast<unsigned long>(s.twai.rxFrames),
           static_cast<unsigned long>(s.twai.txFrames),
           static_cast<unsigned long>(s.twai.busErrors),
           static_cast<unsigned long>(s.twai.rxMissed),
           static_cast<unsigned long>(s.twai.busOffRecoveries));
  json += buf;

  snprintf(buf, sizeof(buf), "\"tpmsValid\":%s,\"tpms\":[%u,%u,%u,%u],\"cands\":[",
           s.veh.tpmsValid ? "true" : "false",
           s.veh.tpmsKpa[0], s.veh.tpmsKpa[1], s.veh.tpmsKpa[2], s.veh.tpmsKpa[3]);
  json += buf;

  for (uint8_t i = 0; i < SPEED_CANDIDATE_COUNT; i++) {
    if (i > 0) json += ",";
    const SpeedCandidateFrame& c = s.veh.speedCandidates[i];
    char hexStr[32] = "";
    size_t pos      = 0;
    for (uint8_t b = 0; b < c.dlc && b < 8; b++) {
      pos += snprintf(hexStr + pos, sizeof(hexStr) - pos, "%s%02X", (b > 0) ? " " : "", c.data[b]);
    }
    snprintf(buf, sizeof(buf), "{\"id\":\"%03lX\",\"seen\":%s,\"hex\":\"%s\"}",
             static_cast<unsigned long>(c.id), c.seen ? "true" : "false", hexStr);
    json += buf;
  }
  json += "]}";

  m_server.send(200, "application/json; charset=utf-8", json);
}

void WebDashboard::handleApiConfigGet() {
  AppConfig c = {};
  if (m_cbs.getConfig) {
    m_cbs.getConfig(c);
  }

  char buf[640];
  snprintf(buf, sizeof(buf),
           "{\"allowCanTx\":%s,\"canTimeoutMs\":%u,"
           "\"relayMasterEnable\":%s,\"blinkPolicy\":%u,"
           "\"speedBlockKmh\":%.2f,\"speedAllowKmh\":%.2f,"
           "\"speedDebounceCount\":%u,\"relayMinHoldMs\":%u,"
           "\"hardTurnMinBlinks\":%u,\"hardTurnConfirmMs\":%u,\"turnReleaseHoldMs\":%u,"
           "\"allowInParkGear\":%s,\"fastHardTurnBy38A\":%s,\"blockOnHazard\":%s,"
           "\"speedFormat\":%u,\"speedCanId\":%u,\"speedByteOffset\":%u,"
           "\"speedScale\":%.5f,\"speedOffset\":%.2f,"
           "\"essEnable\":%s,\"essUseCanTx\":%s,\"essMinSpeedKmh\":%.1f,"
           "\"essDecelThresholdMs2\":%.2f,\"essBrakeMinRaw\":%u,\"essHoldReleaseMs\":%u,"
           "\"comfortBlinkEnable\":%s,\"comfortCooldownMs\":%u}",
           c.allowCanTx ? "true" : "false", c.canTimeoutMs,
           c.relayMasterEnable ? "true" : "false", c.blinkPolicy,
           c.speedBlockKmh, c.speedAllowKmh,
           c.speedDebounceCount, c.relayMinHoldMs,
           c.hardTurnMinBlinks, c.hardTurnConfirmMs, c.turnReleaseHoldMs,
           c.allowInParkGear ? "true" : "false", c.fastHardTurnBy38A ? "true" : "false",
           c.blockOnHazard ? "true" : "false",
           c.speedFormat, c.speedCanId, c.speedByteOffset,
           c.speedScale, c.speedOffset,
           c.essEnable ? "true" : "false", c.essUseCanTx ? "true" : "false", c.essMinSpeedKmh,
           c.essDecelThresholdMs2, c.essBrakeMinRaw, c.essHoldReleaseMs,
           c.comfortBlinkEnable ? "true" : "false", c.comfortCooldownMs);

  m_server.send(200, "application/json; charset=utf-8", buf);
}

void WebDashboard::handleApiConfigPost() {
  AppConfig c = {};
  if (m_cbs.getConfig) {
    m_cbs.getConfig(c);
  }

  auto readBool = [this](const char* key, bool cur) -> bool {
    if (!m_server.hasArg(key)) return cur;
    String v = m_server.arg(key);
    return (v == "1" || v == "true" || v == "on");
  };
  auto readInt = [this](const char* key, long cur) -> long {
    if (!m_server.hasArg(key)) return cur;
    return m_server.arg(key).toInt();
  };
  auto readFloat = [this](const char* key, float cur) -> float {
    if (!m_server.hasArg(key)) return cur;
    return m_server.arg(key).toFloat();
  };

  c.allowCanTx   = readBool("allowCanTx", c.allowCanTx);
  c.canTimeoutMs = static_cast<uint16_t>(readInt("canTimeoutMs", c.canTimeoutMs));

  c.relayMasterEnable  = readBool("relayMasterEnable", c.relayMasterEnable);
  c.blinkPolicy        = static_cast<uint8_t>(readInt("blinkPolicy", c.blinkPolicy));
  c.speedBlockKmh      = readFloat("speedBlockKmh", c.speedBlockKmh);
  c.speedAllowKmh      = readFloat("speedAllowKmh", c.speedAllowKmh);
  c.speedDebounceCount = static_cast<uint8_t>(readInt("speedDebounceCount", c.speedDebounceCount));
  c.relayMinHoldMs     = static_cast<uint16_t>(readInt("relayMinHoldMs", c.relayMinHoldMs));
  c.hardTurnMinBlinks  = static_cast<uint8_t>(readInt("hardTurnMinBlinks", c.hardTurnMinBlinks));
  c.hardTurnConfirmMs  = static_cast<uint16_t>(readInt("hardTurnConfirmMs", c.hardTurnConfirmMs));
  c.turnReleaseHoldMs  = static_cast<uint16_t>(readInt("turnReleaseHoldMs", c.turnReleaseHoldMs));
  c.allowInParkGear    = readBool("allowInParkGear", c.allowInParkGear);
  c.fastHardTurnBy38A  = readBool("fastHardTurnBy38A", c.fastHardTurnBy38A);
  c.blockOnHazard      = readBool("blockOnHazard", c.blockOnHazard);

  c.speedFormat     = static_cast<uint8_t>(readInt("speedFormat", c.speedFormat));
  c.speedCanId      = static_cast<uint16_t>(readInt("speedCanId", c.speedCanId));
  c.speedByteOffset = static_cast<uint8_t>(readInt("speedByteOffset", c.speedByteOffset));
  c.speedScale      = readFloat("speedScale", c.speedScale);
  c.speedOffset     = readFloat("speedOffset", c.speedOffset);

  c.essEnable            = readBool("essEnable", c.essEnable);
  c.essUseCanTx          = readBool("essUseCanTx", c.essUseCanTx);
  c.essMinSpeedKmh       = readFloat("essMinSpeedKmh", c.essMinSpeedKmh);
  c.essDecelThresholdMs2 = readFloat("essDecelThresholdMs2", c.essDecelThresholdMs2);
  c.essBrakeMinRaw       = static_cast<uint16_t>(readInt("essBrakeMinRaw", c.essBrakeMinRaw));
  c.essHoldReleaseMs     = static_cast<uint16_t>(readInt("essHoldReleaseMs", c.essHoldReleaseMs));

  c.comfortBlinkEnable = readBool("comfortBlinkEnable", c.comfortBlinkEnable);
  c.comfortCooldownMs  = static_cast<uint16_t>(readInt("comfortCooldownMs", c.comfortCooldownMs));

  bool ok = m_cbs.applyConfig ? m_cbs.applyConfig(c) : false;
  m_server.send(ok ? 200 : 500, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

void WebDashboard::handleApiOverridePost() {
  if (!m_server.hasArg("mode")) {
    m_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  int m = m_server.arg("mode").toInt();
  if (m < 0 || m > 2) m = 0;
  if (m_cbs.setOverride) {
    m_cbs.setOverride(static_cast<RelayOverrideMode>(m));
  }
  m_server.send(200, "application/json", "{\"ok\":true}");
}

void WebDashboard::handleApiResetPost() {
  bool ok = m_cbs.resetDefaults ? m_cbs.resetDefaults() : false;
  m_server.send(ok ? 200 : 500, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
}
