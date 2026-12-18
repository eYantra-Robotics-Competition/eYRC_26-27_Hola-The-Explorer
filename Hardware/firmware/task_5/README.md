# Task 5 robot firmware (hb_firmware)

The firmware for the ESP32 on each Hola The Explorer robot. It receives a body
velocity `{"vx", "vy", "omega"}` (normalised, -1 to 1) on the MQTT topic
`robot/<name>/cmd_vel`, turns it into three wheel speeds (inverse kinematics,
20 Hz), holds each wheel at its speed with a PID loop on the encoders (50 Hz), and
stops when no command arrives for 500 ms.

The same code comes in two layouts. Use the one that matches your tool:

| Folder | Tool | Open |
| :----- | :--- | :--- |
| `platformio/hb_firmware/` | PlatformIO (VS Code) | the folder that holds `platformio.ini` |
| `arduino/hb_firmware/` | Arduino IDE 2 | `hb_firmware.ino` |

Every robot runs the same firmware. A newly flashed robot is called `r1`: choose its
real name (`r1`, `r2` or `r3`, matching its marker 11, 12 or 13) on its web page at
`http://r1.local/`. The name is kept in the ESP32's flash, so firmware updates do not
change it.

Setup, flashing, and a walkthrough of the code are on the Task 5 pages
**Development Setup** and **Robot Firmware**.

## Build settings

- **PlatformIO:** `platform = espressif32@9.0.0`, board `esp32doit-devkit-v1`,
  PubSubClient 2.8 and ArduinoJson 7. PlatformIO downloads them on the first build.
- **Arduino IDE:** board package "esp32 by Espressif Systems" 3.3.11 or newer, board
  "ESP32 Dev Module", and the libraries PubSubClient (Nick O'Leary) and ArduinoJson 7
  (Benoit Blanchon) from the Library Manager.

## Files

| File | What it holds |
| :--- | :------------ |
| `main.cpp` / `hb_firmware.ino` | Wi-Fi and pin settings, encoders, inverse kinematics, wheel PID, MQTT |
| `OTA.h` | Wi-Fi connection, the web page server, firmware updates over Wi-Fi |
| `ota_page_html.h` | The robot's web page |
| `Settings.h` | The robot's name and MQTT broker, saved in flash |
