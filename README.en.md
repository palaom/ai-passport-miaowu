> Language: [中文](README.md) · [English](README.en.md)

# Meow Passport · AI Passport (今日喵务)

A desktop schedule and task assistant running on **ESP32-C3 AI Passport** hardware.

It is not an official xiaozhi project; it is a secondary development based on the open-source `78/xiaozhi-esp32`, focused on turning voice AI and local schedule management into a small device for everyday desktop use.

## Features

- **Voice task capture**: add, modify and delete schedules through voice dialogue; supports MCP tool calls.
- **Local offline storage**: tasks, tags and settings are saved on the device; you can view and operate them even when offline.
- **Web admin**: connect to the device IP to manage tasks, view status, and scan and save Wi‑Fi.
- **Wi‑Fi quick reconnect**: networks saved in the backend are marked with `*` on the device; tap to connect directly, no repeated password entry.
- **Password protection**: the Wi‑Fi password page on the device shows masks only, no plaintext echo.
- **Low-power screen-off**: screen off timed by the last interaction; key wake supported.
- **OTA upgrade**: in-device OTA updates supported.
- **AI Passport board adaptation**: tuned for the ESP32-C3 + 8MB Flash + touchscreen / buttons / battery hardware configuration.

## Hardware and Environment

- Chip: ESP32-C3
- Flash: 8MB
- Framework: ESP-IDF **v6.1**
- Target board: `FOLOTOY_AI_PASSPORT`
- Display, touch, audio, battery and other peripherals follow the AI Passport board configuration.

## Build

```bash
idf.py set-target esp32c3
idf.py build
```
