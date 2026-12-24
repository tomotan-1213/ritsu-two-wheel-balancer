# 書き込み用のファイル

ビルドしなくても、ブラウザから XIAO ESP32S3 に書き込めるファイルです。書き込み方は [docs/build.md](../../docs/build.md) にあります。

| ファイル | 中身 | 書き込む番地 |
|---|---|---|
| `ritsu.bin` | 本番のファーム | `0x0` |
| `ritsu-check.bin` | 組み立ての点検用。起動の 5 秒後に車輪が回る | `0x0` |

どちらも `firmware/` のソースから作りました。家の Wi-Fi の設定は入っていません。

## 含まれるソフトウェア

| 名前 | 版 | ライセンス |
|---|---|---|
| [Arduino core for the ESP32](https://github.com/espressif/arduino-esp32) | 4.0（PlatformIO の espressif32 9.0.0） | [LGPL-2.1](licenses/LGPL-2.1.txt) |
| [ESP-IDF](https://github.com/espressif/esp-idf) | 上の core に付属 | [Apache-2.0](licenses/Apache-2.0.txt)（[一部は別](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/COPYRIGHT.html)） |
| [ESPAsyncWebServer](https://github.com/ESP32Async/ESPAsyncWebServer) | 3.12.1 | [LGPL-3.0](licenses/ESPAsyncWebServer.txt) |
| [AsyncTCP](https://github.com/ESP32Async/AsyncTCP) | 3.6.1 | [LGPL-3.0](licenses/AsyncTCP.txt) |
| [ArduinoJson](https://github.com/bblanchon/ArduinoJson) | 7.4.3 | [MIT](licenses/ArduinoJson.txt) |
| [ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder) | 6.0.0 | [独自（BSD 系）](licenses/ESP32Encoder.txt) |
| [SparkFun 6DoF LSM6DSV16X](https://github.com/sparkfun/SparkFun_LSM6DSV16X_Arduino_Library) | 1.0.2 | [MIT](licenses/SparkFun_LSM6DSV16X.txt)、ST のドライバは [BSD-3-Clause](licenses/ST_lsm6dsv16x.txt) |

LGPL-3.0 は GPL-3.0 に条件を足したものなので、[GPL-3.0 の全文](licenses/GPL-3.0.txt)も置いています。

This product includes software developed by the "Universidad de Palermo, Argentina" (http://www.palermo.edu/).

ライブラリを差し替えて作り直すときは、`firmware/platformio.ini` の版を変えて `pio run -d firmware` を実行します。
