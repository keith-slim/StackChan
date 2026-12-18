# StackChan Open-Source

<img src="https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1205/K151_stack_chan_main_pictures_01.webp" width="60%">

Here are StackChan related open-source resources, including source code of the StackChan firmware, mobile app (iOS and Android), and server.

Update of this repo could be a little late than the released firmware and mobile app. 

## This fork — `budoux`

This branch is the custom M5Stack CoreS3 StackChan firmware, distinct from
[S3-stackchan](https://github.com/keith-slim/S3-stackchan). The upstream product
description below is retained for reference.

- Self-hosted Gemini Live voice interaction, autonomous utterances, quiet mode,
  sleep/wake greetings, sleep talk and dream remarks.
- Managed speech, face, subtitle and motion lifecycles; event-oriented diagnostics.
- Per-device Gemini Live model and voice selection from the CoreS3 settings Web UI,
  using the AI-Server management token rather than the device connection token.
- Conversation LED acquisition retries when lighting is busy; fixed listening
  colours survive background fades, with LED lifecycle events available for diagnosis.
- Dream remarks are generated from the most recent eligible dream and actual
  successfully played sleep-talk transcript, not fixed phrases. Natural timer
  wake and the existing 30% conditional selection are retained.
- First subtitle page appears on receipt of TTS text; later pages follow PCM
  progress, and only unread pages are reviewed after playback.
- Audio buffer reuse, targeted task wakeups, bounded send batches and asynchronous
  WebSocket opening are supplied by the pinned voice dependency.

### Firmware and companion services

| Component | Branch / location |
| --- | --- |
| Firmware | [firmware](firmware/README.md) (`budoux`) |
| Voice runtime | [keith-slim/xiaozhi-esp32](https://github.com/keith-slim/xiaozhi-esp32/tree/tts-sync) (`tts-sync`, pinned in [repos.json](firmware/repos.json)) |
| AI server | [keith-slim/stackchan-ai-server](https://github.com/keith-slim/stackchan-ai-server/tree/ja-localization) (`ja-localization`) |
| Face/body perception | [keith-slim/stackchan-perception](https://github.com/keith-slim/stackchan-perception) |

See the [firmware README](firmware/README.md) for build/update commands, feature
conditions, memory policy and verification limits. The custom features described
here are not claims about upstream releases or all supported boards.

----

<img src="https://cdn.shopify.com/s/files/1/0056/7689/2250/files/5a589623895f65487717894d9240f6b8.png" width="60%">

**StackChan is a super kawaii AI desktop robot co-created by M5Stack and the user community.** It uses the M5Stack **flagship IoT development kit [CoreS3](https://docs.m5stack.com/en/core/CoreS3)** as its main controller, powered by an ESP32-S3 SoC featuring a 240 MHz dual-core processor, with 16MB Flash and 8MB PSRAM onboard, and supporting Wi-Fi and BLE. The main unit also integrates a 2.0-inch capacitive touch display with a high-strength glass cover, a 0.3 MP camera, a proximity & ambient light sensor, a 9-axis IMU (accelerometer + gyroscope + magnetometer), a microSD card slot, a 1W speaker, dual microphones, and power/reset buttons. 

The **robot body**, connected to the main unit, includes a USB-C interface for power and data, a 550 mAh battery, two feedback servos (360-degree continuous rotation on the horizontal axis and 90-degree movement on the vertical axis), two rows totaling 12 RGB LEDs, infrared transmitter and receiver, a three-zone touch panel, and a full-featured NFC module. 

The **factory firmware** is feature-rich, including an AI Agent, lively and expressive animations, ESP-NOW wireless remote control, and online app downloads. It can connect to a mobile app for video viewing, remote avatar control, and more, and also supports online updates (OTA). The product also supports programming via Arduino, UiFlow2, and other methods, and can connect to various expansion units in the M5Stack ecosystem, making it easy to implement a wide range of custom functions. 

> ⚠️ Do not forcibly rotate any movable parts connected to the motors by hand when you are unsure whether the motors are powered and under control, as this may cause hardware damage. 

- Purchase link: [M5Stack Official Store](https://shop.m5stack.com/products/stackchan-kawaii-co-created-open-source-ai-desktop-robot) | [淘宝 Taobao](https://item.taobao.com/item.htm?id=1042238294510)

- Product document page: [English](https://docs.m5stack.com/en/StackChan) | [日本語](https://docs.m5stack.com/ja/StackChan) | [中文](https://docs.m5stack.com/zh_CN/StackChan)

- Board support package: https://github.com/m5stack/StackChan-BSP

Thank you to the contributors of the StackChan community, especially: 

| ![](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1205/avatar_stack_chan.jpg) | ![](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1205/avatar_takao.jpg) |
| -------------------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| [@stack_chan](https://x.com/stack_chan)                                          | [@mongonta555](https://x.com/mongonta555)                                   |
| Shinya Ishikawa                                                                  | Takao Akaki                                                                 |
