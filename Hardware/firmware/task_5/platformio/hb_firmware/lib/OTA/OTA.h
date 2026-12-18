// Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
// This source code is the intellectual property of e-Yantra, IIT Bombay,
// provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
// Sharing or redistribution of this material, in whole or in part, is not permitted.

// ============================================================================
// OTA.h -- Wi-Fi connection, the robot's web page, and firmware updates over
// Wi-Fi (OTA) for the ESP32
// ----------------------------------------------------------------------------
// MinimalOTA joins the given Wi-Fi network. If that fails within 15 s, it
// starts its own open hotspot "<name>-XXXX" (at http://192.168.4.1/) so the
// robot can still be reached. It announces the robot as http://<name>.local/
// and serves one web page (see ota_page_html.h) with:
//   - a firmware upload (.bin) that flashes the new firmware and restarts,
//   - motor sliders and an electromagnet button, for testing,
//   - the robot settings form (routes added by main.cpp).
//
// Usage (see setup() in main.cpp):
//   MinimalOTA ota;
//   ota.begin("hola", "hola1234", "r1");   // ssid, password, robot name
//   ...and call ota.loop() often.
// ============================================================================
#ifndef MINIMAL_OTA_H
#define MINIMAL_OTA_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <pgmspace.h>
#include <functional>
#include <ArduinoJson.h>
#include "ota_page_html.h"   // OTA_PAGE_HTML: the embedded web page (PROGMEM)

class MinimalOTA {
public:
  // GUI control hooks -- called when the OTA page's motor-control sliders or
  // magnet button POST a command (see ota_page_html.h). Register these
  // (onCmdVel/onMagnet below) so the page's existing controls actually do
  // something instead of hitting a 404.
  using CmdVelCallback = std::function<void(float wheelA, float wheelB, float wheelC)>;
  using MagnetCallback = std::function<void(bool on)>;

  MinimalOTA() : server(80) {}

  // ssid/pass: the network to try first. robotName: identity (page + AP + mDNS).
  void begin(const char* ssid, const char* pass, const char* robotName) {
    _robot = robotName;
    _ssid  = ssid;
    _pass  = pass;

    // Try station mode; fall back to AP if it fails (recovery safety).
    if (!connectSTA(ssid, pass, 15000)) {
      startAP();
    }

    if (MDNS.begin(_robot.c_str()))
      Serial.println(String("mDNS: http://") + _robot + ".local/");

    // --- routes ---
    server.on("/", HTTP_GET, [this](){ handleRoot(); });

    server.on("/api/status",       HTTP_GET,  [this](){ handleStatus(); });

    // GUI control: motor sliders and magnet button on the page above POST here.
    server.on("/api/cmdvel", HTTP_POST, [this](){ handleCmdVel(); });
    server.on("/api/magnet", HTTP_POST, [this](){ handleMagnet(); });

    // OTA: GET is unused (page is at "/"), POST does the flashing.
    server.on("/update", HTTP_POST,
      [this](){
        bool ok = !Update.hasError();
        server.sendHeader("Connection", "close");
        server.send(200, "text/plain", ok ? "OK" : "FAIL");
        if (ok) { delay(600); ESP.restart(); }
      },
      [this](){ handleUpload(); }
    );

    server.begin();
    Serial.println("HTTP server started.");
  }

  void loop() {
    // If we dropped off the network (and aren't intentionally an AP), retry.
    if (!_apMode && WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost, reconnecting...");
      if (!connectSTA(_ssid.c_str(), _pass.c_str(), 15000)) startAP();
    }
    server.handleClient();
  }

  WebServer& web() { return server; }   // in case the sketch wants extra routes

  // Wire the sketch's control logic up to the page's GUI (call before or
  // after begin(), routes read these at request time either way).
  void onCmdVel(CmdVelCallback cb) { _cmdVelCb = cb; }
  void onMagnet(MagnetCallback cb) { _magnetCb = cb; }

private:
  WebServer server;
  String _robot = "esp32";
  String _ssid, _pass;
  bool   _apMode = false;
  CmdVelCallback _cmdVelCb;
  MagnetCallback _magnetCb;

  // ---- wifi ----
  bool connectSTA(const char* ssid, const char* pass, uint32_t timeoutMs) {
    _apMode = false;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(ssid, pass);
    Serial.println(String("Connecting to \"") + ssid + "\" ...");
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) {
      delay(300);
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("Connected. IP: %s (RSSI %d dBm)\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
      return true;
    }
    Serial.println("Connect failed.");
    return false;
  }

  void startAP() {
    _apMode = true;
    WiFi.mode(WIFI_AP);
    // Unique-ish SSID from the chip MAC so multiple robots don't collide.
    uint32_t id = (uint32_t)(ESP.getEfuseMac() & 0xFFFF);
    char apSsid[48];
    snprintf(apSsid, sizeof(apSsid), "%s-%04X", _robot.c_str(), (unsigned)id);
    WiFi.softAP(apSsid);                 // open network for recovery
    _apSsid = apSsid;
    Serial.printf("Hotspot up: SSID \"%s\"  ->  http://%s/\n",
                  apSsid, WiFi.softAPIP().toString().c_str());
  }
  String _apSsid;

  // ---- handlers ----
  void handleRoot() {
    // Inject the robot name into the template token, streamed from PROGMEM.
    String page = FPSTR(OTA_PAGE_HTML);
    page.replace("__ROBOT_NAME__", _robot);
    server.send(200, "text/html", page);
  }

  void handleStatus() {
    String j = "{";
    if (_apMode) {
      j += "\"mode\":\"ap\",";
      j += "\"ssid\":\"" + jsonEsc(_apSsid) + "\",";
      j += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";
      j += "\"rssi\":0";
    } else {
      j += "\"mode\":\"sta\",";
      j += "\"ssid\":\"" + jsonEsc(WiFi.SSID()) + "\",";
      j += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
      j += "\"rssi\":" + String(WiFi.RSSI());
    }
    j += "}";
    server.sendHeader("Connection", "close");
    server.send(200, "application/json", j);
  }

  // Motor sliders POST {"vel":[a,b,c]} (per-wheel rad/s) -- see ota_page_html.h.
  void handleCmdVel() {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, server.arg("plain"));
    JsonArray vel = doc["vel"];
    if (err || vel.isNull() || vel.size() < 3) {
      server.send(400, "text/plain", "bad request");
      return;
    }
    if (_cmdVelCb) _cmdVelCb(vel[0], vel[1], vel[2]);
    server.send(200, "text/plain", "OK");
  }

  // Magnet button POSTs {"on":true/false} -- see ota_page_html.h.
  void handleMagnet() {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, server.arg("plain"));
    if (err) {
      server.send(400, "text/plain", "bad request");
      return;
    }
    if (_magnetCb) _magnetCb(doc["on"] | false);
    server.send(200, "text/plain", "OK");
  }

  // Streaming firmware receiver.
  void handleUpload() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Serial.printf("[OTA] Start: %s\n", up.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize)
        Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.end(true)) Serial.printf("[OTA] Success: %u bytes. Rebooting.\n", up.totalSize);
      else                  Update.printError(Serial);
    }
  }

  static String jsonEsc(const String& s) {
    String o; o.reserve(s.length() + 4);
    for (size_t i = 0; i < s.length(); i++) {
      char c = s[i];
      switch (c) {
        case '"':  o += "\\\""; break;
        case '\\': o += "\\\\"; break;
        case '\n': o += "\\n";  break;
        case '\r': break;
        case '\t': o += "\\t";  break;
        default:
          if ((uint8_t)c < 0x20) { char b[7]; snprintf(b,sizeof(b),"\\u%04x",c); o += b; }
          else o += c;
      }
    }
    return o;
  }
};

#endif // MINIMAL_OTA_H
