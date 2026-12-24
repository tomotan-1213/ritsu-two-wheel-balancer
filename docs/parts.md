# 部品表

Ritsu を 1 台作るのに要る部品です。組み立て方は [build.md](build.md) にあります。値段が分かっている部品の合計は約 10,700 円です（まとめ売りの余りを含む）。ほかに、値段を「—」とした小物、基板、印刷の材料、送料がかかります。

## 電子部品

値段は、秋月が 2026-12-25、Amazon が 2026-12-11〜14 に調べた値です。

| 部品 | 数 | 型番・仕様 | 買う所 | 値段 |
|---|---|---|---|---|
| マイコン | 1 | Seeed Studio XIAO ESP32S3 | [秋月 118078](https://akizukidenshi.com/catalog/g/g118078/) | 1,480 円 |
| IMU | 1 | AE-LSM6DSV16X | [秋月 130950](https://akizukidenshi.com/catalog/g/g130950/) | 1,280 円 |
| モータドライバ | 1 | AE-DRV8835-S | [秋月 109848](https://akizukidenshi.com/catalog/g/g109848/) | 550 円 |
| モータ | 2 | uxcell N20、3 V・750 rpm・1:10、エンコーダと 6 ピンの線つき | [Amazon B0G6SYN4LX](https://www.amazon.co.jp/dp/B0G6SYN4LX)（2 個入り） | 3,142 円 |
| 電池 | 1 | EEMB 603048、3.7 V 900 mAh、保護回路・PH 2 ピンのプラグつき | [Amazon B09DRJS75J](https://www.amazon.co.jp/dp/B09DRJS75J) | 1,169 円 |
| スイッチ | 1 | SS-12D00G3 | [秋月 115707](https://akizukidenshi.com/catalog/g/g115707/) | 20 円 |
| 電池の受け | 1 | B2B-PH-K-S | [秋月 112802](https://akizukidenshi.com/catalog/g/g112802/) | 10 円 |
| 電解コンデンサ（C1） | 1 | 470 µF 35 V | [秋月 102719](https://akizukidenshi.com/catalog/g/g102719/) | 40 円 |
| セラミックコンデンサ（C2） | 1 | 0.1 µF、足の間 2.54 mm | [秋月 113582](https://akizukidenshi.com/catalog/g/g113582/)（10 個入り） | 100 円 |
| 抵抗（R1・R2） | 2 | 100 kΩ 1/6 W | [秋月 116104](https://akizukidenshi.com/catalog/g/g116104/)（100 本入り） | 100 円 |
| ピンヘッダ | 1 | 1×40、2.54 mm。折って使う | [秋月 100167](https://akizukidenshi.com/catalog/g/g100167/) | 35 円 |
| 電線 | 1 | AWG28 相当、10 色 | [秋月 111640](https://akizukidenshi.com/catalog/g/g111640/) | 400 円 |
| 基板 | 1 | 2 層。注文の設定は [build.md](build.md) | JLCPCB（最少 5 枚） | 公式の説明では 5 枚で 2 ドル（2026-12-20）。送料は別 |

IMU は、同じ IC（LSM6DSV16X）を載せた他社の基板とは穴の並びが違うので、必ず AE-LSM6DSV16X を使います。

同じ「N20」でも、寸法・ギア比・線の色は店によって違います。別のモータを使うと、胴体に入らない、線の色が基板の印字と合わない、ゲインが合わない、のどれかになりやすいです。

## ねじ・タイヤ

| 部品 | 数 | 使う所 | 買う所 | 値段 |
|---|---|---|---|---|
| M3 × 5 mm | 6 | 基板 4、スイッチの押さえ板 2 | [秋月 107325](https://akizukidenshi.com/catalog/g/g107325/)（十字のなべ頭、100 個入り） | 990 円 |
| M3 × 8 mm | 2 | IMU | [Amazon B0CQVQ6CQS](https://www.amazon.co.jp/dp/B0CQVQ6CQS) のセットなど | — |
| M3 × 16 mm | 6 | モータの押さえ板 4、胴体の下 2 | 同上 | 同上 |
| M3 × 20 mm | 2 | 胴体の上 | セットに無ければ別に買う | — |
| M3 ナット | 20 | 胴体の溝 14、IMU 4、車輪 2 | [秋月 111521](https://akizukidenshi.com/catalog/g/g111521/)（100 個入り） | 900 円 |
| いもねじ M3 × 4 mm | 2 | 車輪と軸 | [Amazon B075HD1S8Q](https://www.amazon.co.jp/dp/B075HD1S8Q)（10 個入り） | — |
| O リング P36 | 2 | タイヤ。内径 35.7、太さ 3.5 mm | [Amazon B002P8ORUO](https://www.amazon.co.jp/dp/B002P8ORUO)（2 個入り） | 523 円 |

16 mm と 20 mm のねじの頭は、径 6 mm の穴に沈めます。頭の小さい六角穴付きボルト（頭の径 5.5 mm）を選んでください。**長さも変えないでください。** 基板のねじは 6 mm では穴の底に当たり、押さえ板のねじは 15 mm ではナットに届きません。

ねじの長さがそろったセットで、M3 × 5・8・16・20 mm とナット 20 個が入っているものがあれば、それ 1 つで足ります。上の Amazon のセットには 8・16 mm とナットがあり、5 mm はありません。20 mm の有無と頭の径は、商品ページで確かめてください。

## 印刷する部品

PLA で印刷します。印刷の設定は [build.md](build.md) にあります。

| 部品 | 数 | ファイル |
|---|---|---|
| 前の胴体 | 1 | [front.stl](../hardware/print/front.stl) |
| 後ろの胴体 | 1 | [back.stl](../hardware/print/back.stl) |
| モータの押さえ板 | 1 | [motor_clamp.stl](../hardware/print/motor_clamp.stl) |
| スイッチの押さえ板 | 1 | [switch_plate.stl](../hardware/print/switch_plate.stl) |
| 車輪 | **2** | [wheel.stl](../hardware/print/wheel.stl) |

## 工具と消耗品

- 3D プリンタ（180 mm 角の台に全部並ぶ）。印刷サービスに STL を渡しても作れます。
- はんだごて、はんだ、ニッパー、ワイヤストリッパー
- テスター（**電池の + と − の確認に必ず使う**）
- 六角レンチ（M3 のボルトは 2.5 mm、いもねじは 1.5 mm）、十字のドライバー
- 径 3 mm のドリル（車輪の穴がきついときだけ）
- データ通信ができる USB-C の線（充電専用の線では書き込めない）
- はがせる両面テープ（電池とアンテナ用）、絶縁テープ

## 無くてもよい部品

モータの線は、基板にはんだ付けする代わりにコネクタにもできます。そのときは JST ZH 6 ピンの受け（[秋月 114159](https://akizukidenshi.com/catalog/g/g114159/)、20 円）を 2 個と、両端にプラグの付いた線（[Amazon B0HV4JX6SD](https://www.amazon.co.jp/dp/B0HV4JX6SD)）を 2 本足します。線の並びが、同じ番号どうしをつなぐ向きかをテスターで確かめてください。
