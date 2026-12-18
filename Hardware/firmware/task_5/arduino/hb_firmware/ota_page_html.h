// Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
// This source code is the intellectual property of e-Yantra, IIT Bombay,
// provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
// Sharing or redistribution of this material, in whole or in part, is not permitted.

// ============================================================================
// ota_page_html.h -- the robot's web page
// ----------------------------------------------------------------------------
// The whole page (HTML, style and script) is stored in the firmware as one
// string, OTA_PAGE_HTML, so no file system is needed on the ESP32. OTA.h
// serves it at "/" and replaces __ROBOT_NAME__ with the robot's name. To
// change the page, edit the HTML between R"OTAHTML( and )OTAHTML" below.
// ============================================================================
#ifndef OTA_PAGE_HTML_H
#define OTA_PAGE_HTML_H

#include <pgmspace.h>

const char OTA_PAGE_HTML[] PROGMEM = R"OTAHTML(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__ROBOT_NAME__ OTA</title>
<style>
  body{background:#111;color:#eee;font-family:Arial,Helvetica,sans-serif;margin:0;padding:24px}
  .wrap{max-width:1600px;margin:0 auto;display:grid;grid-template-columns:repeat(auto-fit,minmax(380px,1fr));gap:16px;align-items:start}
  h1{font-size:22px;margin:0 0 2px;grid-column:1/-1}
  .sub{color:#888;font-size:13px;margin:0 0 4px;grid-column:1/-1}
  .card{background:#1c1c1c;border:1px solid rgba(255,255,255,.1);border-radius:12px;padding:16px;margin:0}
  .full{grid-column:1/-1}
  .ct{font-weight:bold;margin-bottom:10px}
  .btn{padding:10px 16px;border:none;border-radius:8px;background:#2d6cdf;color:#fff;font-weight:bold;cursor:pointer;font-size:14px}
  .btn:disabled{opacity:.5;cursor:default}
  .btn-warn{background:#e0a800;color:#111}
  .btn-sm{padding:6px 12px;font-size:13px}
  input[type=file]{color:#eee;width:100%}
  input[type=password],input[type=text],input[type=number]{width:100%;box-sizing:border-box;padding:9px;border-radius:8px;border:1px solid #333;background:#000;color:#eee;font-size:14px}
  select{width:100%;box-sizing:border-box;padding:9px;border-radius:8px;border:1px solid #333;background:#000;color:#eee;font-size:14px}
  input[type=range]{width:100%;margin-top:6px}
  progress{width:100%;height:16px}
  .status{color:#aaa;font-size:13px;margin-top:10px}
  .muted{color:#666}
  .flex{display:flex;gap:8px;align-items:center}
  .grow{flex:1}
  .settings-grid{display:grid;grid-template-columns:1fr 1fr;gap:10px 12px}
  .field label{display:block;color:#888;font-size:12px;margin-bottom:5px}
  @media (max-width:480px){ .settings-grid{grid-template-columns:1fr} }
</style>
</head>
<body>
<div class="wrap">
  <h1 id="rname">__ROBOT_NAME__</h1>
  <p class="sub">OTA &amp; recovery &middot; <span id="net">--</span></p>

  <!-- ================= FIRMWARE UPLOAD ================= -->
  <div class="card">
    <div class="ct">Firmware update</div>
    <input type="file" id="fw" accept=".bin">
    <div style="margin-top:12px">
      <button class="btn btn-warn" id="upBtn" onclick="upload()">Upload &amp; Flash</button>
    </div>
    <div style="margin-top:12px"><progress id="pg" value="0" max="100"></progress></div>
    <p class="status" id="upMsg">Choose a .bin to begin.</p>
  </div>

  <!-- ================= MOTOR CONTROL ================= -->
  <div class="card">
    <div class="ct">Motor control</div>
    <div class="muted" style="font-size:12px">Direct per-wheel target velocity (rad/s) -- for testing/tuning without MQTT. Stops automatically if this page stops sending (same cmd_vel watchdog as teleop).</div>

    <div class="muted" style="font-size:12px;margin-top:10px">Wheel A: <span id="mvA">0.0</span> rad/s</div>
    <input type="range" id="slA" min="-30" max="30" step="0.5" value="0" oninput="sendCmdVel()">
    <div class="muted" style="font-size:12px;margin-top:10px">Wheel B: <span id="mvB">0.0</span> rad/s</div>
    <input type="range" id="slB" min="-30" max="30" step="0.5" value="0" oninput="sendCmdVel()">
    <div class="muted" style="font-size:12px;margin-top:10px">Wheel C: <span id="mvC">0.0</span> rad/s</div>
    <input type="range" id="slC" min="-30" max="30" step="0.5" value="0" oninput="sendCmdVel()">

    <div style="margin-top:12px" class="flex">
      <button class="btn btn-sm" style="background:#333" onclick="stopSliders()">Stop</button>
      <button class="btn" id="magnetBtn" onclick="toggleMagnet()">Electromagnet: OFF</button>
    </div>
    <p class="status" id="motorMsg"></p>
  </div>

  <!-- ================= ROBOT SETTINGS ================= -->
  <div class="card full">
    <div class="ct">Robot settings</div>
    <div class="muted" style="font-size:12px">Saved to flash, kept across firmware updates. A new robot name restarts the robot; broker changes take effect within a few seconds.</div>

    <div class="settings-grid" style="margin-top:12px">
      <div class="field full"><label for="robotName">Robot name (must match its marker: r1 = 11, r2 = 12, r3 = 13)</label>
        <select id="robotName"><option>r1</option><option>r2</option><option>r3</option></select></div>
      <div class="field"><label for="mqttBroker">MQTT broker</label><input type="text" id="mqttBroker"></div>
      <div class="field"><label for="mqttPort">MQTT port</label><input type="number" step="1" id="mqttPort"></div>
    </div>

    <div style="margin-top:12px" class="flex">
      <button class="btn" id="saveSettingsBtn" onclick="saveSettings()">Save</button>
      <button class="btn btn-sm" style="background:#333" onclick="loadSettings()">Reload</button>
    </div>
    <p class="status" id="settingsMsg"></p>
  </div>
</div>

<script>
// ---- helpers ----
function $(id){return document.getElementById(id);}

// ---- firmware upload ----
function upload(){
  var f=$('fw').files[0];
  if(!f){$('upMsg').textContent='No file selected.';return;}
  $('upBtn').disabled=true;
  var fd=new FormData(); fd.append('update',f,f.name);
  var x=new XMLHttpRequest(); x.open('POST','/update',true);
  x.upload.onprogress=function(e){ if(e.lengthComputable){
    var p=Math.round(e.loaded/e.total*100); $('pg').value=p; $('upMsg').textContent='Uploading '+p+'%'; }};
  x.onload=function(){ $('upMsg').textContent=(x.status==200)?'Success! Rebooting...':'Failed: '+x.responseText;
    if(x.status==200){ $('fw').value=''; } else { $('upBtn').disabled=false; } };
  x.onerror=function(){ $('upMsg').textContent='Upload error.'; $('upBtn').disabled=false; };
  x.send(fd);
}

// ---- motor control (direct per-wheel velocity, local HTTP -- for testing) ----
function sendCmdVel(){
  var vel=[parseFloat($('slA').value), parseFloat($('slB').value), parseFloat($('slC').value)];
  $('mvA').textContent=vel[0].toFixed(1); $('mvB').textContent=vel[1].toFixed(1); $('mvC').textContent=vel[2].toFixed(1);
  fetch('/api/cmdvel',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({vel:vel})})
    .catch(()=>{ $('motorMsg').textContent='Send failed.'; });
}
function stopSliders(){
  $('slA').value=0; $('slB').value=0; $('slC').value=0;
  sendCmdVel();
}
var magnetOn=false;
function toggleMagnet(){
  var next=!magnetOn;
  fetch('/api/magnet',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({on:next})})
    .then(r=>{ if(!r.ok) throw 0; magnetOn=next; $('magnetBtn').textContent='Electromagnet: '+(magnetOn?'ON':'OFF'); })
    .catch(()=>{ $('motorMsg').textContent='Magnet toggle failed.'; });
}

// ---- status line ----
function pollNet(){
  fetch('/api/status').then(r=>r.json()).then(s=>{
    var t = (s.mode==='ap')
      ? ('Hotspot '+s.ssid+' &middot; '+s.ip)
      : ('On '+s.ssid+' &middot; '+s.ip+' &middot; '+s.rssi+' dBm');
    $('net').innerHTML=t;
  }).catch(()=>{});
}

// ---- robot settings ----
var currentName='__ROBOT_NAME__';
function loadSettings(){
  $('settingsMsg').textContent='Loading...';
  fetch('/api/settings').then(r=>r.json()).then(s=>{
    $('robotName').value=s.robotName; currentName=s.robotName;
    $('mqttBroker').value=s.mqttBroker;
    $('mqttPort').value=s.mqttPort;
    $('settingsMsg').textContent='Loaded current settings.';
  }).catch(()=>{ $('settingsMsg').textContent='Failed to load settings.'; });
}
function saveSettings(){
  $('saveSettingsBtn').disabled=true; $('settingsMsg').textContent='Saving...';
  var name=$('robotName').value;
  if(name!==currentName && !confirm('Rename this robot to '+name+'? It restarts, and its page moves to http://'+name+'.local/')){
    $('saveSettingsBtn').disabled=false; $('settingsMsg').textContent='Not saved.'; return;
  }
  var body={
    robotName:name,
    mqttBroker:$('mqttBroker').value,
    mqttPort:parseInt($('mqttPort').value,10)
  };
  fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})
    .then(r=>r.text().then(t=>({ok:r.ok,t:t}))).then(res=>{
      $('saveSettingsBtn').disabled=false;
      if(res.ok && name!==currentName){
        $('settingsMsg').innerHTML=res.t+' Open <a style="color:#8ab4ff" href="http://'+name+'.local/">http://'+name+'.local/</a> in about 20 seconds.';
      } else { $('settingsMsg').textContent=res.t; }
    })
    .catch(()=>{ $('saveSettingsBtn').disabled=false; $('settingsMsg').textContent='Save failed.'; });
}

pollNet();
loadSettings();
setInterval(pollNet,4000);
setInterval(sendCmdVel,150);
</script>
</body>
</html>

)OTAHTML";

#endif // OTA_PAGE_HTML_H
