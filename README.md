# Ritsu: 手のひらサイズの二輪倒立振子

| 実物 | CAD |
|---|---|
| <img src="docs/figures/photo.jpg" alt="黒い箱形の胴体の左右に車輪が付いた Ritsu の写真" width="300"> | <img src="docs/figures/steps/cad.png" alt="Ritsu の CAD の図。組み上がった姿と、胴体・電池・基板・モータ・車輪に分けた姿" width="560"> |

*写真は回路を手で配線した試作機、CAD は基板版です。車輪の形が少し違います。*

二つの車輪で立ち続ける小さなロボット「Ritsu」の、部品表・基板・3D データ・ファームウェア・制御計算をまとめたリポジトリです。車輪径は 44 mm、質量は約 170 g です。

| したいこと | 読むもの |
|---|---|
| **同じものを 1 台作る** | [docs/build.md](docs/build.md)（作り方）と [docs/parts.md](docs/parts.md)（部品表） |
| **制御だけを自分の機体で使う** | [docs/porting.md](docs/porting.md)（移す手順） |

> 製作・使用は自己責任でお願いします。故障・けが・火災などの損害について、作者は責任を負いません。

## 制御

![センサの値から傾きと位置を推定し、状態フィードバックでモータの出力を決める流れ](docs/figures/overview.svg)
*図: 制御の 1 周期（5 ms）と、事前に行うゲインの計算*

- 制御計算は標準ライブラリだけの C++ で、マイコンに依存しません。実機では ESP32-S3 で動かしました。
- 制御は「PID 制御（2 重ループ）」と「状態フィードバック（LQR）」を切り替えられます。
- 状態フィードバックには、定常カルマンフィルタか、坂や一定の力も推定する外乱オブザーバを組み合わせられます。
- 押されて離れたときは、元の位置へ無理に戻らず、目標の方を機体へ寄せます。

## 制御計算のビルドとシミュレーション

機体を作るだけなら、この章は要りません。Linux か WSL で動きます。CMake 3.16 以上、g++、Python 3.10 以上が必要です。ビルドのときに、テスト用の [Unity](https://github.com/ThrowTheSwitch/Unity) をダウンロードします。

```bash
# 制御計算のビルドと単体テスト（25 件）
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure

# 設計スクリプトとシミュレーションの準備
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python sim/make_model.py

# 初期値のまま、押し・傾きの基準のずれ・指で押す条件で倒れないか
python sim/defaults.py
```

| したいこと | コマンド |
|---|---|
| 状態フィードバックのゲインの計算 | `python design/lqr_design.py` |
| カルマンフィルタと外乱オブザーバの係数の作り直し | `python design/kalman_design.py`（`control/kalman_gains.h` を上書き） |
| PID 制御のゲインの比較 | `python design/pid_design.py` |
| 坂・一定の力・押しのシミュレーション | `python sim/slope.py` |
| 指で押し続けて離すシミュレーション | `python sim/finger.py` |
| 下の結果の図の作り直し | `python sim/plot.py` |

## 結果

平地の実機（手配線の試作機）では、カルマンフィルタと外乱オブザーバのどちらでも、60 秒間倒れずに立ちました（2026-12-24、各設定 1〜2 回）。

![シミュレーションで傾きを急に 10 度足した後、PID 制御も状態フィードバックも元の傾きへ戻る](docs/figures/push.png)
*図: シミュレーションで傾きを急に 10° 足したとき。どちらの制御も倒れずに戻る*

数値と条件は [docs/results.md](docs/results.md) にあります。

## 制限

- 実機の結果とゲインは、手配線の試作機のものです。基板版は設計上の確認までです。
- **坂はシミュレーションだけで、実機では試していません。** シミュレーションでは 10° の坂でも倒れませんが、初期値（`turn_kp` = 0）では向きを直さないので、機体が坂に対して横を向くことがあります。
- 平地の実機では、約 9 秒周期で 4 cm ほど前後に行き来します。
- PID 制御の初期値と、押されたときに目標を寄せる処理は、計算とシミュレーションだけで確かめました。
- モータの力・摩擦・機体の慣性は、資料と設計データからの見積もりです。

## 安全

モータの力で急に動きます。最初は車輪を浮かせて、回る向きを確かめてください。制御計算は次のときに出力を 0 にします。

- 45° 以上傾いたとき、電池が 3.3 V を下回ったとき、`stop()` を呼んだとき
- 電源を入れてから 2 秒間

電池に逆接の保護はありません。差す前に、必ずテスターで + と − を確かめてください。

センサの読み取りの失敗と、制御の周期の乱れは検出しません。呼び出す側でモータを止めてください。電池の保護回路の代わりにもなりません。

## 構成

| 場所 | 中身 |
|---|---|
| [docs/build.md](docs/build.md)・[docs/parts.md](docs/parts.md) | 作り方と部品表 |
| `hardware/print/`・`hardware/cad/` | 印刷する部品の STL と、全体の STEP・HTML |
| `hardware/pcb/` | 基板のガーバー、原寸の図、回路図、KiCad のファイル |
| `firmware/` | XIAO ESP32S3 のファーム。`prebuilt/` にビルド済みのファイル |
| `control/` | 制御計算。`control.h` に全部の設定値と説明、`kalman_gains.h` は自動生成 |
| `design/` | ゲインと係数の計算。`params.json` が機体パラメータ |
| `sim/` | MuJoCo のシミュレーション。制御計算の C++ をそのまま呼ぶ |
| `test/` | 制御計算の単体テスト |
| [docs/algorithm.md](docs/algorithm.md) | 制御の中身（式と理由） |
| [docs/porting.md](docs/porting.md) | 別の機体へ移す手順 |
| [docs/results.md](docs/results.md) | 実機とシミュレーションの結果 |

コードに出てくる「片輪」は、開発中に片側のモータだけで立たせた試験のことです。両輪で使うなら関係ありません。

`hardware/` の HTML は、ダウンロードしてブラウザで開くと、部品を回して見られます。

## AI の利用

コードと文書は、AI（Claude）を使って作成しました。実機で確かめた範囲は [docs/results.md](docs/results.md) に書いています。

## ライセンス

[MIT License](LICENSE)。基板と 3D データも同じです。ビルド済みのファームに含まれるライブラリのライセンスは、[firmware/prebuilt/](firmware/prebuilt/README.md) にあります。
