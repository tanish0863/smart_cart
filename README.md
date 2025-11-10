# smart_cart

A simple ESP32-based smart cart project that exposes a web UI for manual driving, mode selection, and ultrasonic distance monitoring. The ESP32 runs a Wi‑Fi SoftAP and serves a control web page + modes page and a WebSocket server for realtime state updates.

Features
- Web-based gamepad for forward/reverse/left/right/stop and speed control.
- Mode selection page: Manual, Person Following, Line Following.
- Ultrasonic distance sensing with auto-reverse safety behavior.
- WebSocket state broadcast (distance, LED, obstacle status).

Files
- [smart cart codes/code.ino](smart cart codes/code.ino) — main firmware for the ESP32.
- [smart cart codes/index.html](smart cart codes/index.html) — served UI for manual controls and modes.

Quick start (hardware)
- ESP32 development board
- Motor driver connected to these pins (as used in the firmware):
  - L_IN1: 25, L_IN2: 26, R_IN3: 27, R_IN4: 14
  - ENA (left PWM): 32, ENB (right PWM): 33
  - Ultrasonic TRIG: 18, ECHO: 19
  - Onboard LED: 2

Software / Libraries
- Requires these Arduino libraries (installed via Library Manager or PlatformIO):
  - WiFi.h (ESP32 core)
  - ESPAsyncWebServer
  - WebSocketsServer