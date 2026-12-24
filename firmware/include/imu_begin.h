// IMU の初期化（本番と点検用で共有）
#pragma once
#include <SparkFun_LSM6DSV16X.h>

// ライブラリの最初の begin は中で Wire.begin() を呼び直し、その直後の応答の確かめが失敗する（実機で確かめた）。
// 2 回目からは呼び直さないので、番地ごとに 2 回まで試す。
inline bool imu_begin(SparkFun_LSM6DSV16X& imu) {
  for (uint8_t a : {LSM6DSV16X_ADDRESS_HIGH, LSM6DSV16X_ADDRESS_LOW})
    for (int i = 0; i < 2; i++)
      if (imu.begin(a)) return true;
  return false;
}
