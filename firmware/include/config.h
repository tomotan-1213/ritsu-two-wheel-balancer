// ピン割り当てと機体の定数（基板 hardware/pcb の配線と合わせる）
#pragma once

// XIAO ESP32S3 の GPIO 番号（D0〜D10）
constexpr int PIN_BATTERY = 1;     // D0  電池電圧（100k と 100k で半分に分圧）
constexpr int PIN_ENC_L_A = 2;     // D1
constexpr int PIN_ENC_L_B = 3;     // D2
constexpr int PIN_MOT_R_EN = 4;    // D3  DRV8835 BENBL（PWM）
constexpr int PIN_MOT_R_PH = 5;    // D4  DRV8835 BPHASE
constexpr int PIN_MOT_L_EN = 6;    // D5  DRV8835 AENBL（PWM）
constexpr int PIN_MOT_L_PH = 43;   // D6  DRV8835 APHASE（出力。起動直後は UART の送信として揺れるが、ENABLE が止まっているので害はない）
constexpr int PIN_ENC_R_B = 44;    // D7（入力）
constexpr int PIN_ENC_R_A = 7;     // D8
constexpr int PIN_SCL = 8;         // D9
constexpr int PIN_SDA = 9;         // D10
// DRV8835 の MODE は 3.3V につなぐ（PHASE/ENABLE モード）

constexpr float BATTERY_DIVIDER = 2.0f;   // 分圧比

constexpr int CONTROL_HZ = 200;           // 制御の周期
constexpr int TELEMETRY_HZ = 50;          // ブラウザへ送る周期
constexpr int PWM_FREQ = 20000;           // モータの PWM（耳に聞こえない周波数）
constexpr int PWM_BITS = 10;

// 車輪の1回転あたりのエンコーダのカウント（4逓倍）: モータ軸 7 パルス（14 極の磁石）x 4 x ギア比 10。
// uxcell 3V 750RPM（1:10）の商品ページの値（実物では未確認）
constexpr float COUNTS_PER_WHEEL_REV = 7 * 4 * 10;
// モータは 3 V 用を電池（3.0〜4.2 V）で回すので、PWM の最大を 85 %（満充電で平均約 3.6 V）に抑える
constexpr float MOTOR_MAX_DUTY = 0.85f;
constexpr float WHEEL_DIAMETER_M = 0.0437f;  // O リングの外径（はめた状態の値）
