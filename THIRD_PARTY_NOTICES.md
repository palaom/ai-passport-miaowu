# 第三方组件与许可说明

本项目在 MIT License 下开源，但同时包含或依赖以下第三方代码、组件与素材。分发或再发布时请保留各自的版权声明和许可证。

## 上游项目

- **78/xiaozhi-esp32**
  - 许可证：MIT
  - 说明：本项目的通信协议、板级框架和部分基础代码基于该项目二次开发。
  - 上游版权归其作者及贡献者所有。

## 开发框架

- **ESP-IDF**
  - 许可证：Apache License 2.0
  - 说明：ESP32-C3 的编译、外设驱动和系统运行框架。

## 组件管理器依赖

首次构建时，ESP-IDF Component Manager 会根据 `main/idf_component.yml` 和 `dependencies.lock` 拉取依赖。各组件目录下均带有自己的 LICENSE 文件，常见包括：

- `78/esp-wifi-connect`
- `78/esp-ml307`
- `78/xiaozhi-fonts`
- LVGL、esp_lcd、esp_codec_dev 等 Espressif 组件

实际依赖版本以 `dependencies.lock` 为准。再分发时请逐一保留对应组件的许可证和版权声明。

## 素材

`main/assets` 中的字体、音效、图标等素材，其版权归各自作者所有。若要将本项目用于商业分发，请自行确认所用素材的授权范围。
