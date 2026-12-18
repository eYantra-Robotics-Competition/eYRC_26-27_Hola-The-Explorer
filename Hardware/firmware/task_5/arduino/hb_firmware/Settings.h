// Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
// This source code is the intellectual property of e-Yantra, IIT Bombay,
// provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
// Sharing or redistribution of this material, in whole or in part, is not permitted.

// ============================================================================
// Settings.h -- robot settings that can be changed from the web page, saved
// in flash (NVS) so they survive a power cycle and a firmware update
// ----------------------------------------------------------------------------
// RobotSettings holds the robot's name and the MQTT broker's host and port.
// SettingsStore loads them from NVS at boot (falling back to the defaults the
// first time, or for a key that was never saved) and writes them back on
// save(). The robot's name is in here so that every robot can run the same
// build: flash it, then pick r1, r2 or r3 on the robot's web page.
// ============================================================================
#ifndef ROBOT_SETTINGS_H
#define ROBOT_SETTINGS_H

#include <Preferences.h>

struct RobotSettings {
  char robotName[16] = "r1";           // r1, r2 or r3; see isValidRobotName()
  char mqttBroker[64] = "10.42.0.1";   // the laptop, on the "hola" hotspot
  uint16_t mqttPort = 1883;
};

class SettingsStore {
public:
  void begin(const char* nvsNamespace = "robot") {
    _ns = nvsNamespace;
    load();
  }

  const RobotSettings& get() const { return _s; }

  void load() {
    Preferences prefs;
    prefs.begin(_ns.c_str(), /*readOnly=*/true);
    String name = prefs.getString("robotName", _s.robotName);
    if (isValidRobotName(name)) name.toCharArray(_s.robotName, sizeof(_s.robotName));
    String broker = prefs.getString("mqttBroker", _s.mqttBroker);
    broker.toCharArray(_s.mqttBroker, sizeof(_s.mqttBroker));
    _s.mqttPort = prefs.getUShort("mqttPort", _s.mqttPort);
    prefs.end();
  }

  void save(const RobotSettings& s) {
    _s = s;
    Preferences prefs;
    prefs.begin(_ns.c_str(), /*readOnly=*/false);
    prefs.putString("robotName", _s.robotName);
    prefs.putString("mqttBroker", _s.mqttBroker);
    prefs.putUShort("mqttPort", _s.mqttPort);
    prefs.end();
  }

  // A robot name becomes a web address (r1.local), so it may only use
  // lowercase letters, digits and '-', 1 to 15 characters.
  static bool isValidRobotName(const String& n) {
    if (n.length() < 1 || n.length() > 15) return false;
    for (size_t i = 0; i < n.length(); i++) {
      char c = n[i];
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-')) return false;
    }
    return true;
  }

private:
  String _ns;
  RobotSettings _s;
};

#endif // ROBOT_SETTINGS_H
