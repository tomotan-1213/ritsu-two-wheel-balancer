// 書き換えなくても動く。このままなら、機体が出す Wi-Fi「ritsu」につないで http://192.168.4.1/ を開く。
// 家の Wi-Fi からも調整したいときは、このファイルを secrets.h という名前で複製して書き換える（secrets.h は人に渡さない）。
#pragma once
#define WIFI_SSID ""               // 家の Wi-Fi の名前。空ならつなぎに行かない
#define WIFI_PASS ""
#define AP_SSID "ritsu"            // 機体が出す Wi-Fi の名前
#define AP_PASS "ritsu-1234"       // 8 文字以上。人の多い所で使うなら変える
