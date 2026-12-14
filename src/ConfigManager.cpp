/*
 * Copyright 2026 徐畅
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "ConfigManager.h"
#include "Microros.h"
#include "Pid_control.h"
#include <nvs_flash.h>
#include <nvs.h>
#include <ctype.h>
#include <math.h>

extern float Velocity[4];     // 四轮实测速度 mm/s

ConfigManager configManager;  // 全局单例

// ============================================================
// 网页回显转义：SSID / 密码里可能出现引号、&、尖括号
// ============================================================
static String htmlEscape(const char *s)
{
    String out;
    for (const char *p = s; p && *p; p++) {
        switch (*p) {
        case '&':  out += "&amp;";  break;
        case '<':  out += "&lt;";   break;
        case '>':  out += "&gt;";   break;
        case '"':  out += "&quot;"; break;
        case '\'': out += "&#39;";  break;
        default:   out += *p;       break;
        }
    }
    return out;
}

static String htmlEscape(const String &s) { return htmlEscape(s.c_str()); }

// ============================================================
// 全站共用样式（蓝绿配色 · 深色玻璃拟态）
// ============================================================
static const char WEB_CSS[] = R"rawliteral(
:root{
  --bg:#04121a; --card:rgba(9,28,34,.78); --line:rgba(64,231,198,.14);
  --text:#e7fbf7; --muted:#82aaa5; --accent:#12d6b0; --accent2:#2a9df4;
  --ok:#12d6b0; --warn:#ffb454; --danger:#ff6377; --radius:20px;
  --shadow:0 22px 54px rgba(0,0,0,.42);
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:22px 14px 48px;min-height:100vh;
  font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
  color:var(--text);background:var(--bg);
  background-image:radial-gradient(900px 520px at 0% -10%,rgba(18,214,176,.20),transparent 60%),
    radial-gradient(760px 480px at 100% 0%,rgba(42,157,244,.22),transparent 58%),
    radial-gradient(700px 600px at 50% 120%,rgba(18,214,176,.08),transparent 60%);
  background-attachment:fixed;display:flex;justify-content:center}
.wrap{width:100%;max-width:660px}
header{display:flex;align-items:center;gap:12px;margin-bottom:16px;padding:0 4px}
.logo{width:46px;height:46px;border-radius:15px;display:grid;place-items:center;font-size:23px;
  background:linear-gradient(135deg,var(--accent),var(--accent2));
  box-shadow:0 12px 32px rgba(18,214,176,.32)}
.brand b{font-size:18px;letter-spacing:.3px;display:block}
.brand span{font-size:12px;color:var(--muted)}
.pill{margin-left:auto;display:flex;align-items:center;gap:6px;font-size:11.5px;color:var(--ok);
  background:rgba(18,214,176,.10);border:1px solid rgba(18,214,176,.28);padding:6px 11px;border-radius:999px}
.pill.ap{color:var(--warn);background:rgba(255,180,84,.10);border-color:rgba(255,180,84,.30)}
.pill.err{color:var(--danger);background:rgba(255,99,119,.10);border-color:rgba(255,99,119,.30)}
.dot{width:7px;height:7px;border-radius:50%;background:currentColor;animation:pulse 2s infinite}
@keyframes pulse{0%{box-shadow:0 0 0 0 rgba(18,214,176,.45)}
  70%{box-shadow:0 0 0 8px rgba(18,214,176,0)}100%{box-shadow:0 0 0 0 rgba(18,214,176,0)}}
.tabs{display:grid;grid-template-columns:1fr 1fr;gap:7px;padding:5px;margin-bottom:16px;
  background:rgba(255,255,255,.035);border:1px solid var(--line);border-radius:15px}
.tabs a{text-align:center;text-decoration:none;color:var(--muted);padding:10px 12px;border-radius:11px;
  font-size:13.5px;font-weight:600;transition:all .18s}
.tabs a.active{color:#03181c;background:linear-gradient(135deg,var(--accent),var(--accent2));
  box-shadow:0 8px 22px rgba(18,214,176,.24)}
.card{background:var(--card);border:1px solid var(--line);border-radius:var(--radius);
  padding:18px;margin-bottom:14px;backdrop-filter:blur(18px);-webkit-backdrop-filter:blur(18px);
  box-shadow:var(--shadow)}
.card-head{display:flex;align-items:center;gap:11px;margin-bottom:14px}
.ico{width:34px;height:34px;border-radius:11px;display:grid;place-items:center;font-size:17px;flex:none;
  background:linear-gradient(135deg,rgba(18,214,176,.24),rgba(42,157,244,.18));
  border:1px solid rgba(18,214,176,.28)}
.card-head h2{margin:0;font-size:15px;font-weight:600}
.card-head p{margin:3px 0 0;font-size:11.5px;color:var(--muted)}
.field{margin-bottom:14px}
.field:last-child{margin-bottom:0}
label{display:block;font-size:12.5px;color:var(--muted);margin-bottom:7px}
.control{display:flex;align-items:center;background:rgba(255,255,255,.04);
  border:1px solid var(--line);border-radius:12px;transition:border-color .18s,box-shadow .18s,background .18s}
.control:focus-within{border-color:rgba(18,214,176,.65);background:rgba(18,214,176,.06);
  box-shadow:0 0 0 4px rgba(18,214,176,.12)}
.control .prefix{padding-left:13px;font-size:15px;opacity:.6;flex:none}
.control input{flex:1;width:100%;min-width:0;padding:12px 13px;border:0;outline:0;
  background:transparent;color:var(--text);font-size:15px;font-family:inherit}
.control input::placeholder{color:#4f7773}
.unit{padding:0 13px 0 6px;font-size:11.5px;color:var(--muted);white-space:nowrap;flex:none}
.eye{border:0;background:none;color:var(--accent);font-size:12px;padding:0 13px;cursor:pointer;flex:none}
.seg{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.seg input{position:absolute;opacity:0;pointer-events:none}
.seg label{display:flex;align-items:center;justify-content:center;gap:7px;margin:0;cursor:pointer;
  padding:12px 8px;border-radius:12px;font-size:13.5px;color:var(--muted);
  background:rgba(255,255,255,.03);border:1px solid var(--line);transition:all .18s}
.seg input:checked+label{color:#03181c;border-color:rgba(18,214,176,.6);
  background:linear-gradient(135deg,rgba(18,214,176,.85),rgba(42,157,244,.8));
  box-shadow:0 8px 22px rgba(18,214,176,.18)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.hint{font-size:11.5px;color:#668f8a;margin:7px 0 0;line-height:1.6}
.formula{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11.5px;
  background:rgba(255,255,255,.04);border:1px dashed rgba(64,231,198,.18);
  padding:10px 12px;border-radius:10px;color:#9fd8cf;margin-top:9px;line-height:1.7;overflow-x:auto}
.btn{width:100%;margin-top:4px;padding:14px;border:0;border-radius:14px;cursor:pointer;
  font-size:15px;font-weight:700;letter-spacing:.4px;color:#03181c;font-family:inherit;
  background:linear-gradient(135deg,var(--accent),var(--accent2));
  box-shadow:0 14px 32px rgba(18,214,176,.26);transition:transform .16s,box-shadow .16s,filter .16s}
.btn:hover{filter:brightness(1.06);box-shadow:0 18px 38px rgba(18,214,176,.34)}
.btn:active{transform:translateY(1px)}
.btn:disabled{opacity:.55;cursor:not-allowed;filter:none;transform:none}
.btn.ghost{background:rgba(255,255,255,.04);color:var(--text);border:1px solid var(--line);
  box-shadow:none;font-weight:600}
.btn.ghost:hover{background:rgba(18,214,176,.10);border-color:rgba(18,214,176,.35)}
.banner{font-size:12.5px;line-height:1.7;color:var(--warn);background:rgba(255,180,84,.09);
  border:1px solid rgba(255,180,84,.28);border-radius:13px;padding:11px 14px;margin-bottom:14px}
footer{text-align:center;color:#4f7773;font-size:11.5px;line-height:1.9;margin-top:20px}
.tag{color:#8fc9c0;border:1px solid var(--line);border-radius:999px;padding:3px 10px;
  background:rgba(255,255,255,.03)}
@media(max-width:560px){
  .grid2{grid-template-columns:1fr}
  .pill{font-size:10.5px;padding:5px 9px}
}
)rawliteral";

// ============================================================
// 统一风格的结果页（保存成功 / 校验失败 / NVS 写入失败）
// ============================================================
static String resultPage(bool ok, const String &title, const String &detail)
{
    String h = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#04121a">
<title>X_ROSCAR · 保存结果</title>
<style>
:root{--accent:#12d6b0;--accent2:#2a9df4;--text:#e7fbf7;--muted:#82aaa5}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;min-height:100vh;padding:36px 18px;display:flex;align-items:center;justify-content:center;
font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
color:var(--text);background:#04121a;
background-image:radial-gradient(820px 480px at 50% -10%,rgba(18,214,176,.22),transparent 60%),
radial-gradient(620px 420px at 100% 110%,rgba(42,157,244,.22),transparent 60%)}
.card{width:100%;max-width:440px;background:rgba(9,28,34,.78);border:1px solid rgba(64,231,198,.14);
border-radius:20px;padding:30px 24px;text-align:center;box-shadow:0 26px 60px rgba(0,0,0,.42);
backdrop-filter:blur(18px);-webkit-backdrop-filter:blur(18px)}
.ic{width:58px;height:58px;margin:0 auto 16px;border-radius:18px;display:grid;place-items:center;
font-size:27px;background:linear-gradient(135deg,rgba(18,214,176,.26),rgba(42,157,244,.18));
border:1px solid rgba(18,214,176,.3)}
h1{font-size:18px;margin:0 0 12px;letter-spacing:.3px}
.detail{font-size:13px;line-height:2;color:var(--muted);margin:0 0 22px}
.detail b{color:var(--text);font-weight:600}
a.btn{display:block;text-decoration:none;padding:13px;border-radius:13px;color:#03181c;font-weight:700;
font-size:14.5px;background:linear-gradient(135deg,var(--accent),var(--accent2));
box-shadow:0 12px 30px rgba(18,214,176,.28)}
.tag{display:inline-block;font-size:11px;padding:3px 11px;border-radius:999px;margin-top:16px}
.ok{color:#12d6b0;border:1px solid rgba(18,214,176,.3);background:rgba(18,214,176,.1)}
.bad{color:#ff6377;border:1px solid rgba(255,99,119,.3);background:rgba(255,99,119,.1)}
</style>
</head>
<body>
<div class="card">
<div class="ic">)rawliteral";
    h += ok ? "✅" : "⚠️";
    h += R"rawliteral(</div>
<h1>)rawliteral";
    h += title;
    h += R"rawliteral(</h1>
<p class="detail">)rawliteral";
    h += detail;
    h += R"rawliteral(</p>
)rawliteral";
    h += ok ? R"rawliteral(<a class="btn" href="/config">返回配置页</a>)rawliteral"
            : R"rawliteral(<a class="btn" href="/config">← 返回修改</a>)rawliteral";
    h += R"rawliteral(
<div><span class="tag )rawliteral";
    h += ok ? "ok" : "bad";
    h += R"rawliteral(">)rawliteral";
    h += ok ? "已写入 NVS · 设备即将重启" : "配置未保存";
    h += R"rawliteral(</span></div>
</div>
</body>
</html>
)rawliteral";
    return h;
}

// ============================================================
// 页面：控制页
// ============================================================
static String buildControlPage(const ConfigData &cfg, bool configMode, const String &ip)
{
    String html = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#04121a">
<title>X_ROSCAR · 控制台</title>
<style>)rawliteral";
    html += WEB_CSS;
    html += R"rawliteral(
.wrap{max-width:560px}
.telemetry{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:4px}
.wheel{background:rgba(255,255,255,.035);border:1px solid var(--line);border-radius:12px;padding:9px 6px;text-align:center}
.wheel span{display:block;font-size:10.5px;color:var(--muted);margin-bottom:3px}
.wheel b{font-size:14px;font-weight:600;font-variant-numeric:tabular-nums}
.wheel small{font-size:9.5px;color:#5c8883;font-weight:400}
.info-row{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px;font-size:11.5px;color:var(--muted)}
.info-row span{background:rgba(255,255,255,.035);border:1px solid var(--line);border-radius:9px;padding:5px 9px}
.info-row b{color:var(--text);font-weight:600}
.sliders{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-bottom:16px}
.slider label{display:flex;justify-content:space-between;align-items:center;font-size:12px;color:var(--muted);margin-bottom:6px}
.slider label b{color:var(--accent);font-variant-numeric:tabular-nums}
input[type=range]{width:100%;accent-color:var(--accent);height:22px;cursor:pointer}
.pad-area{display:flex;flex-direction:column;align-items:center;gap:12px}
.pad{display:grid;grid-template-columns:repeat(3,66px);grid-template-rows:repeat(3,66px);gap:8px;
  touch-action:none;user-select:none;-webkit-user-select:none}
.pad button,.rot button{border:1px solid var(--line);background:rgba(255,255,255,.045);color:var(--text);
  border-radius:16px;font-size:22px;font-family:inherit;cursor:pointer;display:grid;place-items:center;
  transition:transform .1s,background .12s,border-color .12s;touch-action:none;user-select:none;-webkit-user-select:none}
.pad button:active,.pad button.on,.rot button:active,.rot button.on{
  background:linear-gradient(135deg,rgba(18,214,176,.9),rgba(42,157,244,.85));color:#03181c;
  border-color:transparent;transform:scale(.95)}
.pad .stop{background:rgba(255,99,119,.14);border-color:rgba(255,99,119,.38);color:#ff8b99;font-size:12px;font-weight:700;letter-spacing:.5px}
.pad .stop:active,.pad .stop.on{background:linear-gradient(135deg,#ff6377,#ff475d);color:#fff;border-color:transparent}
body.diff .strafe{visibility:hidden;pointer-events:none}
.rot{display:grid;grid-template-columns:1fr 1fr;gap:10px;width:100%;max-width:274px}
.rot button{height:50px;font-size:13.5px;font-weight:600;display:flex;align-items:center;justify-content:center;gap:7px}
.rot button span{font-size:19px}
.safety{text-align:center;font-size:11.5px;color:#668f8a;line-height:1.7;margin-top:12px}
.safety b{color:var(--accent)}
.cmd-bar{display:flex;align-items:center;justify-content:center;gap:10px;margin-top:12px;
  font-size:12px;color:var(--muted);min-height:20px;flex-wrap:wrap}
.cmd-bar b{color:var(--accent);font-weight:600}
.cmd-bar .err{color:var(--danger)}
.diff-tip{display:none;text-align:center;margin:10px 0 0;color:#8fb7b1}
body.diff .diff-tip{display:block}
@media(max-width:520px){
  .sliders{grid-template-columns:1fr}
  .pad{grid-template-columns:repeat(3,62px);grid-template-rows:repeat(3,62px)}
}
</style>
</head>
<body class=")rawliteral";
    if (cfg.kin_type == 0) html += "diff";
    html += R"rawliteral(">
<div class="wrap">
<header>
  <div class="logo">🤖</div>
  <div class="brand"><b>X_ROSCAR</b><span>Web 控制台</span></div>
  <div class="pill )rawliteral";
    html += configMode ? "ap" : "";
    html += R"rawliteral(" id="modePill"><span class="dot"></span><span id="modeText">)rawliteral";
    html += configMode ? "配网模式" : "在线";
    html += R"rawliteral(</span></div>
</header>

<nav class="tabs">
  <a class="active" href="/">🎮 控制</a>
  <a href="/config">⚙️ 配置</a>
</nav>
)rawliteral";
    if (configMode) {
        html += R"rawliteral(<div class="banner">当前处于配网 / 配置模式，电机已刹车、PID 未运行，控制功能已禁用。请前往 <a href="/config" style="color:inherit">配置页</a> 填写参数，保存重启后即可正常控制。</div>)rawliteral";
    }
    html += R"rawliteral(
<section class="card">
  <div class="card-head">
    <div class="ico">📡</div>
    <div><h2>底盘状态</h2><p>四轮实测速度 · 指令看门狗 500ms</p></div>
  </div>
  <div class="telemetry">
    <div class="wheel"><span>左前 FL</span><b id="w0">0</b> <small>mm/s</small></div>
    <div class="wheel"><span>左后 RL</span><b id="w1">0</b> <small>mm/s</small></div>
    <div class="wheel"><span>右后 RR</span><b id="w2">0</b> <small>mm/s</small></div>
    <div class="wheel"><span>右前 FR</span><b id="w3">0</b> <small>mm/s</small></div>
  </div>
  <div class="info-row">
    <span>IP：<b id="ipText">)rawliteral";
    html += htmlEscape(ip);
    html += R"rawliteral(</b></span>
    <span>mDNS：<b>x_roscar.local</b></span>
    <span>底盘：<b id="kinText">)rawliteral";
    html += (cfg.kin_type == 1) ? "麦克纳姆" : "四轮差速";
    html += R"rawliteral(</b></span>
  </div>
</section>

<section class="card">
  <div class="card-head">
    <div class="ico">🎮</div>
    <div><h2>方向控制</h2><p>按住行驶，松手即停 · 支持键盘</p></div>
  </div>
  <div class="sliders">
    <div class="slider">
      <label>移动速度 <b><span id="maxVVal">0.30</span> m/s</b></label>
      <input type="range" id="maxV" min="0.10" max="0.80" step="0.05" value="0.30">
    </div>
    <div class="slider">
      <label>旋转速度 <b><span id="maxWVal">1.20</span> rad/s</b></label>
      <input type="range" id="maxW" min="0.30" max="2.50" step="0.10" value="1.20">
    </div>
  </div>
  <div class="pad-area">
    <div class="pad">
      <button type="button" class="strafe" data-dir="1,1,0" aria-label="左前">↖</button>
      <button type="button" data-dir="1,0,0" aria-label="前进">↑</button>
      <button type="button" class="strafe" data-dir="1,-1,0" aria-label="右前">↗</button>
      <button type="button" class="strafe" data-dir="0,1,0" aria-label="左移">←</button>
      <button type="button" class="stop" id="stopBtn" aria-label="停止">停止</button>
      <button type="button" class="strafe" data-dir="0,-1,0" aria-label="右移">→</button>
      <button type="button" class="strafe" data-dir="-1,1,0" aria-label="左后">↙</button>
      <button type="button" data-dir="-1,0,0" aria-label="后退">↓</button>
      <button type="button" class="strafe" data-dir="-1,-1,0" aria-label="右后">↘</button>
    </div>
    <div class="rot">
      <button type="button" data-dir="0,0,1" aria-label="左转"><span>⟲</span>左转</button>
      <button type="button" data-dir="0,0,-1" aria-label="右转"><span>⟳</span>右转</button>
    </div>
    <p class="hint diff-tip">当前为四轮差速模式：左右平移 / 斜向不可用，请用 ↑ ↓ 和左转 / 右转；需要横移请到配置页切换为麦克纳姆。</p>
    <div class="cmd-bar"><span id="moveState">未移动</span><span class="err" id="cmdErr"></span></div>
    <div class="safety">键盘：<b>W/S</b> 前后 · <b>A/D</b> 平移 · <b>Q/E</b> 旋转 · <b>空格</b> 急停<br>
    <b>按住</b>持续移动，<b>轻点</b>会短促点动后自动停止<br>
    页面关闭或指令中断超过 <b>500ms</b> 自动停车</div>
  </div>
</section>

<footer>X_ROSCAR · WEB CONTROL<br><span class="tag">蓝绿控制台</span></footer>
</div>
<script>
(function(){
  var body = document.body;
  var configMode = )rawliteral";
    html += configMode ? "true" : "false";
    html += R"rawliteral(;
  var maxV = document.getElementById('maxV');
  var maxW = document.getElementById('maxW');
  var maxVVal = document.getElementById('maxVVal');
  var maxWVal = document.getElementById('maxWVal');
  var state = { padDir: null, keys: {}, timer: null, wasMoving: false, pulseTimer: null };
  var moveStateEl = document.getElementById('moveState');
  var cmdErrEl = document.getElementById('cmdErr');
  var btnList = [];
  var lastCmdErrorShown = false;

  function showErr(text){
    if (!cmdErrEl) return;
    cmdErrEl.textContent = text || '';
  }

  function updateMoveState(d){
    if (!moveStateEl) return;
    var parts = [];
    var v = parseFloat(maxV.value).toFixed(2);
    var w = parseFloat(maxW.value).toFixed(2);
    if (d.x > 0) parts.push('前进 ' + v + ' m/s');
    else if (d.x < 0) parts.push('后退 ' + v + ' m/s');
    if (d.y > 0) parts.push('左移 ' + v + ' m/s');
    else if (d.y < 0) parts.push('右移 ' + v + ' m/s');
    if (d.z > 0) parts.push('左转 ' + w + ' rad/s');
    else if (d.z < 0) parts.push('右转 ' + w + ' rad/s');
    moveStateEl.textContent = parts.length ? parts.join(' · ') : '已停止';
    moveStateEl.style.color = parts.length ? 'var(--accent)' : '';
  }

  function computeDir(){
    var x = 0, y = 0, z = 0;
    if (state.padDir) { x = state.padDir.x; y = state.padDir.y; z = state.padDir.z; }
    var k = state.keys;
    if (k['w'] || k['arrowup'])    x += 1;
    if (k['s'] || k['arrowdown'])  x -= 1;
    if (k['a'])                    y += 1;
    if (k['d'])                    y -= 1;
    if (k['q'])                    z += 1;
    if (k['e'])                    z -= 1;
    x = Math.max(-1, Math.min(1, x));
    y = Math.max(-1, Math.min(1, y));
    z = Math.max(-1, Math.min(1, z));
    return { x: x, y: y, z: z };
  }

  function sendCmd(d){
    var vx = (d.x * parseFloat(maxV.value)).toFixed(3);
    var vy = (d.y * parseFloat(maxV.value)).toFixed(3);
    var wz = (d.z * parseFloat(maxW.value)).toFixed(3);
    showErr('');
    fetch('/api/cmd?vx=' + vx + '&vy=' + vy + '&wz=' + wz, {
      method: 'POST', cache: 'no-store', keepalive: true
    }).then(function(r){
      return r.json().then(function(j){
        if (!r.ok || !j.ok) throw new Error(j.error || ('HTTP ' + r.status));
        lastCmdErrorShown = false;
      });
    }).catch(function(err){
      if (!lastCmdErrorShown) {
        lastCmdErrorShown = true;
        var msg = (err && err.message) ? err.message : '网络错误';
        if (msg === 'Failed to fetch') msg = '请求失败（连接中断）';
        showErr('指令发送失败：' + msg);
      }
    });
  }

  function sendStop(){
    fetch('/api/stop', { method: 'POST', cache: 'no-store', keepalive: true }).catch(function(){});
  }

  function refresh(){
    if (configMode) return;
    var d = computeDir();
    var moving = !!(d.x || d.y || d.z);
    if (moving) {
      updateMoveState(d);
      sendCmd(d);
      if (!state.timer) state.timer = setInterval(function(){ sendCmd(computeDir()); }, 120);
    } else {
      if (state.timer) { clearInterval(state.timer); state.timer = null; }
      if (state.wasMoving) {
        updateMoveState(d);
        sendStop();
      }
    }
    state.wasMoving = moving;
  }

  function clearPad(){
    if (state.pulseTimer) { clearTimeout(state.pulseTimer); state.pulseTimer = null; }
    state.padDir = null;
    btnList.forEach(function(item){
      item.btn._pressed = false;
      item.btn.classList.remove('on');
    });
    refresh();
  }

  document.querySelectorAll('[data-dir]').forEach(function(btn){
    var parts = (btn.dataset.dir || '0,0,0').split(',').map(Number);
    var val = { x: parts[0], y: parts[1], z: parts[2] };
    btn._pressed = false;
    btn._pressStart = 0;
    btnList.push({ btn: btn, val: val });

    function down(e){
      if (configMode) return;
      if (e && e.preventDefault) e.preventDefault();
      if (btn._pressed) return;
      btn._pressed = true;
      btn._pressStart = Date.now();
      if (state.pulseTimer) { clearTimeout(state.pulseTimer); state.pulseTimer = null; }
      if (e && e.pointerId !== undefined && btn.setPointerCapture) {
        try { btn.setPointerCapture(e.pointerId); } catch (err) {}
      }
      btn.classList.add('on');
      state.padDir = val;
      refresh();
    }

    function up(e){
      if (!btn._pressed) return;
      btn._pressed = false;
      var held = Date.now() - btn._pressStart;
      if (held < 220) {
        // 轻点：保持一小段点动，避免按下/松开间隔太短车还没动就停了
        if (state.pulseTimer) clearTimeout(state.pulseTimer);
        state.pulseTimer = setTimeout(function(){
          state.pulseTimer = null;
          if (state.padDir === val) state.padDir = null;
          btn.classList.remove('on');
          refresh();
        }, 380);
      } else {
        btn.classList.remove('on');
        if (state.padDir === val) state.padDir = null;
        refresh();
      }
    }

    if (window.PointerEvent) {
      btn.addEventListener('pointerdown', down);
      btn.addEventListener('pointerup', up);
      btn.addEventListener('pointercancel', up);
      btn.addEventListener('lostpointercapture', up);
    } else {
      btn.addEventListener('touchstart', down, { passive: false });
      btn.addEventListener('touchend', up);
      btn.addEventListener('touchcancel', up);
      btn.addEventListener('mousedown', down);
      btn.addEventListener('mouseup', up);
      btn.addEventListener('mouseleave', up);
    }
    btn.addEventListener('contextmenu', function(e){ e.preventDefault(); });
  });

  // 兜底：手指/鼠标在按钮外松开或窗口失焦时，立即清空所有按压状态
  ['pointerup', 'pointercancel', 'mouseup', 'touchend', 'touchcancel'].forEach(function(ev){
    window.addEventListener(ev, function(){
      var any = false;
      btnList.forEach(function(item){
        if (item.btn._pressed) {
          any = true;
          item.btn._pressed = false;
          item.btn.classList.remove('on');
        }
      });
      if (any) {
        state.padDir = null;
        refresh();
      }
    });
  });

  var stopBtn = document.getElementById('stopBtn');
  if (stopBtn) {
    function stopNow(e){
      if (e && e.preventDefault) e.preventDefault();
      if (configMode) return;
      clearPad();
      state.keys = {};
      refresh();
    }
    if (window.PointerEvent) stopBtn.addEventListener('pointerdown', stopNow);
    else {
      stopBtn.addEventListener('touchstart', stopNow, { passive: false });
      stopBtn.addEventListener('mousedown', stopNow);
    }
  }

  window.addEventListener('keydown', function(e){
    if (configMode) return;
    var key = e.key.toLowerCase();
    if (key === ' ') {
      e.preventDefault();
      if (state.pulseTimer) { clearTimeout(state.pulseTimer); state.pulseTimer = null; }
      state.padDir = null; state.keys = {};
      btnList.forEach(function(item){
        item.btn._pressed = false;
        item.btn.classList.remove('on');
      });
      refresh();
      return;
    }
    if (['w','a','s','d','q','e','arrowup','arrowdown','arrowleft','arrowright'].indexOf(key) >= 0) {
      e.preventDefault();
      if (!state.keys[key]) { state.keys[key] = true; refresh(); }
    }
  });
  window.addEventListener('keyup', function(e){
    var key = e.key.toLowerCase();
    if (state.keys[key]) { delete state.keys[key]; refresh(); }
  });
  window.addEventListener('blur', function(){
    if (state.pulseTimer) { clearTimeout(state.pulseTimer); state.pulseTimer = null; }
    state.padDir = null;
    state.keys = {};
    btnList.forEach(function(item){
      item.btn._pressed = false;
      item.btn.classList.remove('on');
    });
    refresh();
  });
  document.addEventListener('visibilitychange', function(){
    if (document.hidden) {
      if (state.pulseTimer) { clearTimeout(state.pulseTimer); state.pulseTimer = null; }
      state.padDir = null; state.keys = {};
      btnList.forEach(function(item){
        item.btn._pressed = false;
        item.btn.classList.remove('on');
      });
      refresh();
    }
  });
  window.addEventListener('beforeunload', function(){
    if (navigator.sendBeacon) navigator.sendBeacon('/api/stop');
  });

  maxV.addEventListener('input', function(){
    maxVVal.textContent = parseFloat(maxV.value).toFixed(2);
    if (state.wasMoving) sendCmd(computeDir());
  });
  maxW.addEventListener('input', function(){
    maxWVal.textContent = parseFloat(maxW.value).toFixed(2);
    if (state.wasMoving) sendCmd(computeDir());
  });

  var modePill = document.getElementById('modePill');
  var modeText = document.getElementById('modeText');
  var ipText = document.getElementById('ipText');
  var kinText = document.getElementById('kinText');
  function poll(){
    fetch('/api/status', { cache: 'no-store' }).then(function(r){ return r.json(); }).then(function(j){
      if (j.wheels) {
        for (var i = 0; i < 4; i++) {
          var el = document.getElementById('w' + i);
          if (el) el.textContent = Math.round(j.wheels[i]);
        }
      }
      if (j.ip && ipText) ipText.textContent = j.ip;
      if (j.kin !== undefined) {
        body.classList.toggle('diff', j.kin === 0);
        if (kinText) kinText.textContent = j.kin === 1 ? '麦克纳姆' : '四轮差速';
      }
      if (modePill && modeText) {
        var ap = j.mode === 'AP';
        modePill.classList.toggle('ap', ap);
        modeText.textContent = ap ? '配网模式' : '在线';
      }
    }).catch(function(){});
  }
  if (!configMode) { poll(); setInterval(poll, 400); }
})();
</script>
</body>
</html>
)rawliteral";
    return html;
}

// ============================================================
// 页面：配置页（网络 / 运动学 / 编码器 / PID）
// ============================================================
static String buildConfigPage(const ConfigData &cfg, bool configMode)
{
    static const char *wheelNames[4] = { "左前 FL", "左后 RL", "右后 RR", "右前 FR" };
    static const char *motorNames[4] = { "电机 1", "电机 2", "电机 3", "电机 4" };

    String html = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#04121a">
<title>X_ROSCAR · 参数配置</title>
<style>)rawliteral";
    html += WEB_CSS;
    html += R"rawliteral(
.layout{display:grid;grid-template-columns:1fr 1fr;gap:14px;align-items:start}
.layout .card{margin-bottom:0}
.span2{grid-column:1 / -1}
.pid-head,.pid-row{display:grid;grid-template-columns:1.15fr 1fr 1fr 1fr;gap:8px;align-items:center}
.pid-head{font-size:11px;color:var(--muted);padding:0 4px 7px;letter-spacing:.4px}
.pid-row{margin-bottom:8px}
.pid-row:last-of-type{margin-bottom:0}
.wname{font-size:12.5px;line-height:1.3}
.wname small{display:block;font-size:10px;color:#5c8883;margin-top:2px}
.pid-row .control{border-radius:10px}
.pid-row .control input{padding:9px 10px;font-size:13px;font-variant-numeric:tabular-nums}
.pid-actions{margin-top:14px}
.msg{font-size:12px;margin-top:10px;line-height:1.6;min-height:18px}
.msg.ok{color:var(--ok)}
.msg.bad{color:var(--danger)}
.brand .sub{font-size:11px;color:var(--muted);display:block;margin-top:2px}
@media(max-width:640px){
  .layout{grid-template-columns:1fr}
  .pid-head,.pid-row{grid-template-columns:1fr 1fr 1fr 1fr;gap:6px}
  .pid-row .control input{padding:8px 6px;font-size:12.5px}
  .wname{font-size:11.5px}
}
</style>
</head>
<body>
<div class="wrap">
<header>
  <div class="logo">🤖</div>
  <div class="brand"><b>X_ROSCAR</b><span>参数配置中心</span></div>
  <div class="pill )rawliteral";
    html += configMode ? "ap" : "";
    html += R"rawliteral("><span class="dot"></span>)rawliteral";
    html += configMode ? "配网模式" : "在线";
    html += R"rawliteral(</div>
</header>

<nav class="tabs">
  <a href="/">🎮 控制</a>
  <a class="active" href="/config">⚙️ 配置</a>
</nav>
)rawliteral";
    if (configMode) {
        html += R"rawliteral(<div class="banner">配网模式：手机连接热点 <b>CAR_CONFIG</b>，浏览器访问 <b>192.168.4.1</b>。保存后设备将重启并连接所填 WiFi。</div>)rawliteral";
    }
    html += R"rawliteral(
<form action="/save" method="POST">
<div class="layout">
  <section class="card span2">
    <div class="card-head">
      <div class="ico">📶</div>
      <div><h2>网络与上位机</h2><p>2.4 GHz 热点 · micro-ROS Agent</p></div>
    </div>
    <div class="grid2">
      <div class="field">
        <label>热点名称 SSID</label>
        <div class="control"><span class="prefix">📡</span>
          <input name="ssid" value=")rawliteral";
    html += htmlEscape(cfg.ssid);
    html += R"rawliteral(" required autocomplete="off" spellcheck="false">
        </div>
      </div>
      <div class="field">
        <label>热点密码</label>
        <div class="control"><span class="prefix">🔒</span>
          <input name="pass" id="pw" type="password" value=")rawliteral";
    html += htmlEscape(cfg.password);
    html += R"rawliteral(" autocomplete="new-password">
          <button type="button" class="eye" id="eye">显示</button>
        </div>
      </div>
      <div class="field">
        <label>Agent IP / mDNS 主机名（运行 micro-ROS 的电脑）</label>
        <div class="control"><span class="prefix">🖥️</span>
          <input name="ip" placeholder="192.168.1.100 或 pc.local" maxlength="63" value=")rawliteral";
    html += htmlEscape(cfg.agent_ip);
    html += R"rawliteral(" required autocomplete="off" spellcheck="false">
        </div>
        <p class="hint">支持 IPv4 或 mDNS 主机名（如 ubuntu.local）；电脑需开启 mDNS/avahi</p>
      </div>
      <div class="field">
        <label>Agent UDP 端口</label>
        <div class="control"><span class="prefix">🔌</span>
          <input name="port" type="number" min="1024" max="65535" value=")rawliteral";
    html += String(cfg.agent_port);
    html += R"rawliteral(" required>
        </div>
        <p class="hint">diff 用 8888，mecanum 用 8889；需与 agent 启动端口一致</p>
      </div>
    </div>
    <div class="field" style="margin-top:14px">
      <label>机器人命名空间</label>
      <div class="control"><span class="prefix">🏷️</span>
        <input name="ns" type="text" maxlength="15" placeholder="diff" value=")rawliteral";
    html += htmlEscape(cfg.robot_ns);
    html += R"rawliteral(" autocomplete="off" spellcheck="false">
      </div>
      <p class="hint">diff 或 mecanum；留空表示根命名空间（单机兼容）</p>
    </div>
  </section>

  <section class="card">
    <div class="card-head">
      <div class="ico">🛞</div>
      <div><h2>底盘运动学</h2><p>正逆解与里程计参数</p></div>
    </div>
    <div class="field">
      <label>驱动模型</label>
      <div class="seg">
        <input type="radio" name="kin_type" id="k0" value="0")rawliteral";
    if (cfg.kin_type == 0) html += " checked";
    html += R"rawliteral(><label for="k0">🚗 四轮差速</label>
        <input type="radio" name="kin_type" id="k1" value="1")rawliteral";
    if (cfg.kin_type == 1) html += " checked";
    html += R"rawliteral(><label for="k1">🦀 麦克纳姆</label>
      </div>
    </div>
    <div class="grid2">
      <div class="field">
        <label>轮距（左右中心距）</label>
        <div class="control"><input name="track" type="number" step="1" min="50" max="1000" value=")rawliteral";
    html += String(cfg.track, 1);
    html += R"rawliteral("><span class="unit">mm</span></div>
      </div>
      <div class="field">
        <label>轴距（前后中心距）</label>
        <div class="control"><input name="wheel_base" type="number" step="1" min="0" max="1000" value=")rawliteral";
    html += String(cfg.wheel_base, 1);
    html += R"rawliteral("><span class="unit">mm</span></div>
      </div>
    </div>
    <div class="field">
      <label>角速度校准系数</label>
      <div class="control"><span class="prefix">↻</span>
        <input name="omega_scale" type="number" step="0.01" min="0.5" max="2" value=")rawliteral";
    html += String(cfg.omega_scale, 3);
    html += R"rawliteral(">
      </div>
      <p class="hint">原地转多了就调小（&lt;1），转不够就调大（&gt;1）</p>
    </div>
  </section>

  <section class="card">
    <div class="card-head">
      <div class="ico">📈</div>
      <div><h2>编码器标定</h2><p>更换轮子 / 编码器后重新填写</p></div>
    </div>
    <div class="field">
      <label>脉冲当量 MM_PER_TICK</label>
      <div class="control"><span class="prefix">⏱️</span>
        <input name="mm_per_tick" type="number" step="0.001" min="0.001" max="20" value=")rawliteral";
    html += String(cfg.mm_per_tick, 4);
    html += R"rawliteral(">
        <span class="unit">mm / tick</span>
      </div>
      <p class="hint">每个编码器计数对应的轮子位移，默认 0.2800</p>
      <div class="formula">π × 轮径(mm) ÷ (PPR × 2 × 减速比)<br>也可实测：直行距离 ÷ 计数差</div>
    </div>
  </section>

  <div class="span2">
    <button class="btn" type="submit">保存配置并重启</button>
  </div>
</div>
</form>

<section class="card" style="margin-top:14px">
  <div class="card-head">
    <div class="ico">🎛️</div>
    <div><h2>PID 参数</h2><p>四轮独立参数 · 保存后立即生效，无需重启</p></div>
  </div>
  <div class="pid-head">
    <span>轮子 / 电机</span><span>Kp</span><span>Ki</span><span>Kd</span>
  </div>
)rawliteral";

    for (int i = 0; i < 4; i++) {
        html += R"rawliteral(  <div class="pid-row">
    <div class="wname">)rawliteral";
        html += wheelNames[i];
        html += R"rawliteral(<small>)rawliteral";
        html += motorNames[i];
        html += R"rawliteral(</small></div>
    <div class="control"><input class="pid-input" name="kp)rawliteral";
        html += String(i + 1);
        html += R"rawliteral(" type="number" step="0.0001" min="0" max="100" inputmode="decimal" value=")rawliteral";
        html += String(cfg.pid_kp[i], 4);
        html += R"rawliteral("></div>
    <div class="control"><input class="pid-input" name="ki)rawliteral";
        html += String(i + 1);
        html += R"rawliteral(" type="number" step="0.0001" min="0" max="100" inputmode="decimal" value=")rawliteral";
        html += String(cfg.pid_ki[i], 4);
        html += R"rawliteral("></div>
    <div class="control"><input class="pid-input" name="kd)rawliteral";
        html += String(i + 1);
        html += R"rawliteral(" type="number" step="0.0001" min="0" max="100" inputmode="decimal" value=")rawliteral";
        html += String(cfg.pid_kd[i], 4);
        html += R"rawliteral("></div>
  </div>
)rawliteral";
    }

    html += R"rawliteral(  <div class="pid-actions">
    <button class="btn ghost" type="button" id="pidSave">保存并应用 PID 参数</button>
    <div class="msg" id="pidMsg"></div>
  </div>
</section>

<footer>配置写入 ESP32 NVS 闪存，掉电不丢失<br>
<span class="tag">X_ROSCAR · CONFIG CENTER</span></footer>
</div>
<script>
(function(){
  var pw = document.getElementById('pw'), eye = document.getElementById('eye');
  if (eye) {
    eye.onclick = function(){
      var show = pw.type === 'password';
      pw.type = show ? 'text' : 'password';
      eye.textContent = show ? '隐藏' : '显示';
    };
  }

  var pidSave = document.getElementById('pidSave');
  var pidMsg = document.getElementById('pidMsg');
  if (pidSave) {
    pidSave.onclick = function(){
      var body = new URLSearchParams();
      var bad = null;
      document.querySelectorAll('.pid-input').forEach(function(inp){
        var v = inp.value.trim();
        var f = Number(v);
        if (v === '' || !isFinite(f) || f < 0 || f > 100) {
          if (!bad) bad = inp.name + ' 参数无效（应在 0 ~ 100）';
          inp.style.borderColor = 'rgba(255,99,119,.7)';
        } else {
          inp.style.borderColor = '';
          body.append(inp.name, v);
        }
      });
      if (bad) {
        pidMsg.className = 'msg bad';
        pidMsg.textContent = '❌ ' + bad;
        return;
      }
      pidSave.disabled = true;
      pidMsg.className = 'msg';
      pidMsg.textContent = '正在保存…';
      fetch('/api/pid', {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
        body: body.toString()
      }).then(function(r){ return r.json().then(function(j){ return { ok: r.ok, j: j }; }); })
        .then(function(res){
          if (res.ok && res.j.ok) {
            pidMsg.className = 'msg ok';
            pidMsg.textContent = '✅ PID 参数已写入 NVS 并立即生效';
          } else {
            pidMsg.className = 'msg bad';
            pidMsg.textContent = '❌ ' + (res.j.error || '保存失败');
          }
        }).catch(function(){
          pidMsg.className = 'msg bad';
          pidMsg.textContent = '❌ 请求失败，请检查网络连接';
        }).then(function(){ pidSave.disabled = false; });
    };
  }
})();
</script>
</body>
</html>
)rawliteral";
    return html;
}

ConfigManager::ConfigManager() : server_(nullptr), configMode_(false)
{
    memset(&config_, 0, sizeof(config_));
    loadKinematicsDefaults();
}

// 运动学 / PID 默认值：与改造前的四轮差速模型、原 PID 参数一致
void ConfigManager::loadKinematicsDefaults()
{
    // 网络/命名空间默认值：老固件 NVS 里没有这两个 key 时保持单机兼容
    config_.agent_port  = 8888;
    config_.robot_ns[0] = '\0';

    config_.kin_type    = 0;        // 四轮差速
    config_.track       = 165.0f;   // 轮距 mm
    config_.wheel_base  = 0.0f;     // 轴距 mm（差速不用）
    config_.omega_scale = 1.0f;     // 不校准
    config_.mm_per_tick = 0.28f;    // 每计数 0.28 mm（原标定值）

    // PID 默认值（电机 1~4 / 轮子 FL、RL、RR、FR）
    static const float kp[4] = { 0.28f, 0.254f, 0.255f, 0.255f };
    static const float ki[4] = { 0.10f, 0.08f,  0.08f,  0.09f  };
    static const float kd[4] = { 0.01f, 0.05f,  0.01f,  0.01f  };
    for (int i = 0; i < 4; i++) {
        config_.pid_kp[i] = kp[i];
        config_.pid_ki[i] = ki[i];
        config_.pid_kd[i] = kd[i];
    }
}

void ConfigManager::begin()
{
    // 初始化 NVS 闪存
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    loadFromNVS();
}

bool ConfigManager::isConfigured()
{
    return strlen(config_.ssid) > 0 && strlen(config_.agent_ip) > 0;
}

ConfigData ConfigManager::getConfig()
{
    return config_;
}

// ============================================================
// 统一的 Web 路由注册（AP 配网 / STA 正常模式共用）
// ============================================================
void ConfigManager::registerRoutes()
{
    server_->on("/", std::bind(&ConfigManager::handleRoot, this));
    server_->on("/config", std::bind(&ConfigManager::handleConfigPage, this));
    server_->on("/save", HTTP_POST, std::bind(&ConfigManager::handleSave, this));
    server_->on("/api/cmd", HTTP_POST, std::bind(&ConfigManager::handleApiCmd, this));
    server_->on("/api/stop", HTTP_POST, std::bind(&ConfigManager::handleApiStop, this));
    server_->on("/api/status", HTTP_GET, std::bind(&ConfigManager::handleApiStatus, this));
    server_->on("/api/pid", HTTP_POST, std::bind(&ConfigManager::handleApiPid, this));
    server_->onNotFound(std::bind(&ConfigManager::handleNotFound, this));
}

// ============================================================
// 正常运行时：STA 模式下启动 Web 控制台
// ============================================================
void ConfigManager::startWeb()
{
    configMode_ = false;
    if (server_) {
        server_->stop();
        delete server_;
        server_ = nullptr;
    }
    server_ = new WebServer(80);
    registerRoutes();
    server_->begin();
}

// ============================================================
// AP 配网模式：开启热点 + Web 服务器
// ============================================================
void ConfigManager::startAP()
{
    configMode_ = true;

    if (server_) {
        server_->stop();
        delete server_;
        server_ = nullptr;
    }

    WiFi.mode(WIFI_AP);
    delay(100);

    bool ok = WiFi.softAP("CAR_CONFIG");
    if (!ok) {
        // 之前还处于 STA 连接中/驱动状态异常时，第一次起热点可能失败，重试一次
        Serial.println("⚠️ softAP 启动失败，重试...");
        WiFi.softAPdisconnect(true);
        delay(200);
        WiFi.mode(WIFI_AP);
        delay(100);
        ok = WiFi.softAP("CAR_CONFIG");
    }

    IPAddress apIP = WiFi.softAPIP();
    Serial.println("\n========================================");
    Serial.println("手机连接热点: CAR_CONFIG（无密码）");
    Serial.printf("  打开浏览器访问: http://%s/\n", apIP.toString().c_str());
    Serial.println("========================================\n");

    server_ = new WebServer(80);
    registerRoutes();
    server_->begin();
}

void ConfigManager::handleClient()
{
    if (server_) server_->handleClient();
}

// ============================================================
// Web 页面
// ============================================================
void ConfigManager::handleRoot()
{
    if (configMode_) {
        handleConfigPage();
        return;
    }
    String ip = WiFi.localIP().toString();
    server_->sendHeader("Cache-Control", "no-store, no-cache");
    server_->send(200, "text/html", buildControlPage(config_, configMode_, ip));
}

void ConfigManager::handleConfigPage()
{
    String ip = configMode_ ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
    (void)ip;
    server_->sendHeader("Cache-Control", "no-store, no-cache");
    server_->send(200, "text/html", buildConfigPage(config_, configMode_));
}

// ============================================================
// API: 下发速度指令 / 停车 / 状态查询
// ============================================================
void ConfigManager::handleApiCmd()
{
    if (configMode_) {
        server_->send(409, "application/json", "{\"ok\":false,\"error\":\"config mode\"}");
        return;
    }
    if (!server_->hasArg("vx") && !server_->hasArg("vy") && !server_->hasArg("wz")) {
        server_->send(400, "application/json", "{\"ok\":false,\"error\":\"missing velocity\"}");
        return;
    }

    float vx = server_->hasArg("vx") ? server_->arg("vx").toFloat() : 0.0f;
    float vy = server_->hasArg("vy") ? server_->arg("vy").toFloat() : 0.0f;
    float wz = server_->hasArg("wz") ? server_->arg("wz").toFloat() : 0.0f;
    if (isnan(vx) || isinf(vx)) vx = 0.0f;
    if (isnan(vy) || isinf(vy)) vy = 0.0f;
    if (isnan(wz) || isinf(wz)) wz = 0.0f;

    // 限幅，避免网页误发极端速度
    if (vx >  1.5f) vx =  1.5f;
    if (vx < -1.5f) vx = -1.5f;
    if (vy >  1.5f) vy =  1.5f;
    if (vy < -1.5f) vy = -1.5f;
    if (wz >  6.0f) wz =  6.0f;
    if (wz < -6.0f) wz = -6.0f;

    Robot_ApplyVelocity(vx, vy, wz);
    server_->send(200, "application/json", "{\"ok\":true}");
}

void ConfigManager::handleApiStop()
{
    Robot_Stop();
    server_->send(200, "application/json", "{\"ok\":true}");
}

void ConfigManager::handleApiStatus()
{
    String ip = configMode_ ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
    String json;
    json.reserve(192);
    json += "{\"ok\":true,\"mode\":\"";
    json += configMode_ ? "AP" : "STA";
    json += "\",\"ip\":\"";
    json += ip;
    json += "\",\"kin\":";
    json += String(config_.kin_type);
    json += ",\"wheels\":[";
    for (int i = 0; i < 4; i++) {
        if (i) json += ",";
        json += String(Velocity[i], 2);
    }
    json += "]}";
    server_->send(200, "application/json", json);
}

// ============================================================
// API: 保存 PID 参数（写入 NVS 并立即生效，无需重启）
// ============================================================
void ConfigManager::handleApiPid()
{
    float kp[4], ki[4], kd[4];
    for (int i = 0; i < 4; i++) {
        String nk = String("kp") + String(i + 1);
        String ni = String("ki") + String(i + 1);
        String nd = String("kd") + String(i + 1);
        if (!server_->hasArg(nk) || !server_->hasArg(ni) || !server_->hasArg(nd)) {
            server_->send(400, "application/json",
                "{\"ok\":false,\"error\":\"缺少 PID 参数\"}");
            return;
        }
        kp[i] = server_->arg(nk).toFloat();
        ki[i] = server_->arg(ni).toFloat();
        kd[i] = server_->arg(nd).toFloat();

        const char *err = nullptr;
        if (isnan(kp[i]) || isinf(kp[i]) || kp[i] < 0 || kp[i] > 100) err = "Kp 超出范围（0 ~ 100）";
        else if (isnan(ki[i]) || isinf(ki[i]) || ki[i] < 0 || ki[i] > 100) err = "Ki 超出范围（0 ~ 100）";
        else if (isnan(kd[i]) || isinf(kd[i]) || kd[i] < 0 || kd[i] > 100) err = "Kd 超出范围（0 ~ 100）";
        if (err) {
            String msg = String("{\"ok\":false,\"error\":\"") + err + "\"}";
            server_->send(400, "application/json", msg);
            return;
        }
    }

    // 备份旧值，写 NVS 失败时回滚内存配置
    float old_kp[4], old_ki[4], old_kd[4];
    memcpy(old_kp, config_.pid_kp, sizeof(old_kp));
    memcpy(old_ki, config_.pid_ki, sizeof(old_ki));
    memcpy(old_kd, config_.pid_kd, sizeof(old_kd));

    for (int i = 0; i < 4; i++) {
        config_.pid_kp[i] = kp[i];
        config_.pid_ki[i] = ki[i];
        config_.pid_kd[i] = kd[i];
    }

    if (!saveToNVS()) {
        memcpy(config_.pid_kp, old_kp, sizeof(old_kp));
        memcpy(config_.pid_ki, old_ki, sizeof(old_ki));
        memcpy(config_.pid_kd, old_kd, sizeof(old_kd));
        server_->send(500, "application/json",
            "{\"ok\":false,\"error\":\"写入 NVS 失败，请重试\"}");
        return;
    }

    Pid_ApplyParams();   // 立即热更新到四个 PID 控制器
    server_->send(200, "application/json", "{\"ok\":true}");
}

// ============================================================
// 保存配置 → 写入 NVS → 重启
// ============================================================
void ConfigManager::handleSave()
{
    String ssid = server_->arg("ssid");
    String pass = server_->arg("pass");
    String ip   = server_->arg("ip");
    int agent_port = server_->hasArg("port")
        ? server_->arg("port").toInt() : config_.agent_port;
    String robot_ns = server_->hasArg("ns")
        ? server_->arg("ns") : String(config_.robot_ns);

    if (ssid.length() == 0 || ip.length() == 0) {
        server_->send(200, "text/html",
            resultPage(false, "信息不完整", "SSID 与 Agent IP 不能为空。"));
        return;
    }

    // ── 运动学 / 编码器参数：逐项校验，任何一项不合法就整体不保存 ──
    //    避免出现"SSID 存了新值、轴距还是旧值"的半套配置
    int   kin_type    = server_->hasArg("kin_type")    ? server_->arg("kin_type").toInt()      : config_.kin_type;
    float track       = server_->hasArg("track")       ? server_->arg("track").toFloat()       : config_.track;
    float wheel_base  = server_->hasArg("wheel_base")  ? server_->arg("wheel_base").toFloat()  : config_.wheel_base;
    float omega_scale = server_->hasArg("omega_scale") ? server_->arg("omega_scale").toFloat() : config_.omega_scale;
    float mm_per_tick = server_->hasArg("mm_per_tick") ? server_->arg("mm_per_tick").toFloat() : config_.mm_per_tick;

    String err;
    if (agent_port < 1024 || agent_port > 65535) {
        err = "Agent 端口应在 1024 ~ 65535 之间";
    } else if (ip.length() > 63) {
        err = "Agent 地址不能超过 63 个字符";
    } else {
        for (size_t i = 0; i < ip.length(); ++i) {
            char c = ip[i];
            if (!isalnum((unsigned char)c) && c != '.' && c != '-' && c != '_') {
                err = "Agent 地址只能包含字母、数字、点、短横线、下划线";
                break;
            }
        }
    }
    if (err.length() == 0) {
        if (robot_ns.length() > 15) {
            err = "机器人命名空间不能超过 15 个字符";
        } else {
            for (size_t i = 0; i < robot_ns.length(); ++i) {
                char c = robot_ns[i];
                if (!isalnum((unsigned char)c) && c != '_') {
                    err = "命名空间只能包含字母、数字、下划线";
                    break;
                }
            }
        }
    }

    if (err.length() == 0) {
        if (kin_type != 0 && kin_type != 1)          err = "底盘类型只能是 0(差速) 或 1(麦克纳姆)";
        else if (track < 50 || track > 1000)         err = "轮距应在 50 ~ 1000 mm 之间";
        else if (wheel_base < 0 || wheel_base > 1000) err = "轴距应在 0 ~ 1000 mm 之间";
        else if (omega_scale < 0.5f || omega_scale > 2.0f) err = "角速度校准系数应在 0.5 ~ 2.0 之间";
        else if (mm_per_tick < 0.001f || mm_per_tick > 20.0f) err = "脉冲当量应在 0.001 ~ 20 mm/tick 之间";
        else if (kin_type == 1 && wheel_base <= 0)   err = "麦克纳姆轮必须填写轴距（前后轮中心距）";
    }

    if (err.length() > 0) {
        server_->send(200, "text/html", resultPage(false, "参数校验失败", err));
        return;
    }

    strncpy(config_.ssid,     ssid.c_str(), sizeof(config_.ssid) - 1);
    strncpy(config_.password, pass.c_str(), sizeof(config_.password) - 1);
    strncpy(config_.agent_ip, ip.c_str(),   sizeof(config_.agent_ip) - 1);
    strncpy(config_.robot_ns, robot_ns.c_str(), sizeof(config_.robot_ns) - 1);
    config_.agent_ip[sizeof(config_.agent_ip) - 1] = '\0';
    config_.robot_ns[sizeof(config_.robot_ns) - 1] = '\0';
    config_.agent_port  = (uint16_t)agent_port;
    config_.kin_type    = (uint8_t)kin_type;
    config_.track       = track;
    config_.wheel_base  = wheel_base;
    config_.omega_scale = omega_scale;
    config_.mm_per_tick = mm_per_tick;

    bool saved = saveToNVS();

    // 把真正写进去的内容回显到网页上，避免"以为存好了其实没有"
    String detail;
    if (saved) {
        detail  = "SSID：<b>" + htmlEscape(ssid) + "</b><br>";
        detail += "密码长度：<b>" + String(pass.length()) + "</b><br>";
        detail += "Agent 地址：<b>" + htmlEscape(ip) + "</b> · 端口：<b>" + String(agent_port) + "</b><br>";
        detail += "命名空间：<b>" + htmlEscape(robot_ns.length() ? robot_ns : String("root")) + "</b><br>";
        detail += "底盘：<b>" + String(kin_type == 1 ? "麦克纳姆轮" : "四轮差速") + "</b><br>";
        detail += "轮距：<b>" + String(track, 1) + " mm</b> · 轴距：<b>" + String(wheel_base, 1) + " mm</b><br>";
        detail += "角速度系数：<b>" + String(omega_scale, 3) + "</b><br>";
        detail += "脉冲当量：<b>" + String(mm_per_tick, 4) + " mm/tick</b>";
        detail += "<br><br>即将重启并连接该热点（必须为 <b>2.4GHz</b>）";
    }

    server_->send(200, "text/html",
        saved ? resultPage(true, "配置已保存", detail)
              : resultPage(false, "写入 NVS 失败", "配置没有保存，请重试。"));

    if (!saved) return;     // 没存进去就别重启，免得又回到配网

    delay(1000);
    ESP.restart();
}

void ConfigManager::handleNotFound()
{
    server_->send(404, "text/plain", "404 Not Found");
}

// ============================================================
// 设置默认配置（仅在 NVS 无配置时生效）
// ============================================================
void ConfigManager::setDefaults(const char *ssid, const char *pass, const char *ip)
{
    if (strlen(config_.ssid) == 0) {
        strncpy(config_.ssid,     ssid, sizeof(config_.ssid) - 1);
        strncpy(config_.password, pass, sizeof(config_.password) - 1);
        strncpy(config_.agent_ip, ip,   sizeof(config_.agent_ip) - 1);
    } else {
        Serial.println("📂 使用 NVS 中保存的配置");
    }
}

// ============================================================
// NVS 读写
// ============================================================
bool ConfigManager::saveToNVS()
{
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READWRITE, &nvs) != ESP_OK) {
        Serial.println("❌ NVS 打不开，配置保存失败");
        return false;
    }

    bool ok = true;
    ok &= (nvs_set_str(nvs, "ssid", config_.ssid) == ESP_OK);
    ok &= (nvs_set_str(nvs, "pass", config_.password) == ESP_OK);
    ok &= (nvs_set_str(nvs, "ip",   config_.agent_ip) == ESP_OK);
    ok &= (nvs_set_u16(nvs, "port", config_.agent_port) == ESP_OK);
    ok &= (nvs_set_str(nvs, "ns",   config_.robot_ns) == ESP_OK);
    // 运动学参数：NVS 没有 float 类型，长度按 mm 取整、系数按 ×1000 存
    ok &= (nvs_set_u8 (nvs, "kin_type",    config_.kin_type) == ESP_OK);
    ok &= (nvs_set_i32(nvs, "track",       (int32_t)lroundf(config_.track)) == ESP_OK);
    ok &= (nvs_set_i32(nvs, "wheelbase",   (int32_t)lroundf(config_.wheel_base)) == ESP_OK);
    ok &= (nvs_set_i32(nvs, "omega_scale", (int32_t)lroundf(config_.omega_scale * 1000.0f)) == ESP_OK);
    // 脉冲当量：×10000 存，保留 0.0001 mm 精度（0.28 → 2800）
    ok &= (nvs_set_i32(nvs, "mmpt",        (int32_t)lroundf(config_.mm_per_tick * 10000.0f)) == ESP_OK);
    // PID 参数：×10000 存，保留 4 位小数
    for (int i = 0; i < 4; i++) {
        char key[8];
        snprintf(key, sizeof(key), "kp%d", i);
        ok &= (nvs_set_i32(nvs, key, (int32_t)lroundf(config_.pid_kp[i] * 10000.0f)) == ESP_OK);
        snprintf(key, sizeof(key), "ki%d", i);
        ok &= (nvs_set_i32(nvs, key, (int32_t)lroundf(config_.pid_ki[i] * 10000.0f)) == ESP_OK);
        snprintf(key, sizeof(key), "kd%d", i);
        ok &= (nvs_set_i32(nvs, key, (int32_t)lroundf(config_.pid_kd[i] * 10000.0f)) == ESP_OK);
    }
    ok &= (nvs_commit(nvs) == ESP_OK);
    nvs_close(nvs);

    if (!ok) {
        Serial.println("❌ 配置写入 NVS 失败");
        return false;
    }
    return true;
}

bool ConfigManager::loadFromNVS()
{
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READONLY, &nvs) != ESP_OK) return false;

    size_t len;
    len = sizeof(config_.ssid);
    nvs_get_str(nvs, "ssid", config_.ssid, &len);
    len = sizeof(config_.password);
    nvs_get_str(nvs, "pass", config_.password, &len);
    len = sizeof(config_.agent_ip);
    nvs_get_str(nvs, "ip",   config_.agent_ip, &len);

    // 网络隔离参数：老固件没有这些 key，读失败保留默认值（端口 8888 / 根命名空间）
    uint16_t port = 8888;
    if (nvs_get_u16(nvs, "port", &port) == ESP_OK && port >= 1024)
        config_.agent_port = port;
    size_t ns_len = sizeof(config_.robot_ns);
    if (nvs_get_str(nvs, "ns", config_.robot_ns, &ns_len) != ESP_OK)
        config_.robot_ns[0] = '\0';

    // 运动学 / 编码器参数：老固件的 NVS 里没有这些 key，读失败就保留构造函数里的默认值
    uint8_t kin_type = 0;
    if (nvs_get_u8(nvs, "kin_type", &kin_type) == ESP_OK && kin_type <= 1)
        config_.kin_type = kin_type;

    int32_t iv = 0;
    if (nvs_get_i32(nvs, "track", &iv) == ESP_OK && iv >= 50 && iv <= 1000)
        config_.track = (float)iv;
    if (nvs_get_i32(nvs, "wheelbase", &iv) == ESP_OK && iv >= 0 && iv <= 1000)
        config_.wheel_base = (float)iv;
    if (nvs_get_i32(nvs, "omega_scale", &iv) == ESP_OK && iv >= 500 && iv <= 2000)
        config_.omega_scale = (float)iv / 1000.0f;
    if (nvs_get_i32(nvs, "mmpt", &iv) == ESP_OK && iv >= 10 && iv <= 200000)
        config_.mm_per_tick = (float)iv / 10000.0f;

    // PID 参数：老固件没有这些 key，读失败保留默认值
    for (int i = 0; i < 4; i++) {
        char key[8];
        snprintf(key, sizeof(key), "kp%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_kp[i] = (float)iv / 10000.0f;
        snprintf(key, sizeof(key), "ki%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_ki[i] = (float)iv / 10000.0f;
        snprintf(key, sizeof(key), "kd%d", i);
        if (nvs_get_i32(nvs, key, &iv) == ESP_OK && iv >= 0 && iv <= 1000000)
            config_.pid_kd[i] = (float)iv / 10000.0f;
    }

    nvs_close(nvs);

    // ⚠️ 确保字符串都以 '\0' 结尾，防止 printf/fromString 读到越界脏数据
    config_.ssid[sizeof(config_.ssid) - 1]         = '\0';
    config_.password[sizeof(config_.password) - 1] = '\0';
    config_.agent_ip[sizeof(config_.agent_ip) - 1] = '\0';
    config_.robot_ns[sizeof(config_.robot_ns) - 1] = '\0';

    return strlen(config_.ssid) > 0;
}

void ConfigManager::clearConfig()
{
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_erase_all(nvs);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
    memset(&config_, 0, sizeof(config_));
    loadKinematicsDefaults();
    Serial.println("🗑️ 配置已清除");
}
