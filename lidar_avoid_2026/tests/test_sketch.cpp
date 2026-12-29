// lidar_drive.ino를 PC에서 돌려 보는 시험 — 실제 보드 · 모터가 아니라 가짜 라이브러리를 쓴다.
//   g++ -std=c++17 -I mock test_sketch.cpp -o /tmp/test_sketch && /tmp/test_sketch
#include "mock/Car_Library.h"
#include "../lidar_drive/lidar_drive.ino"
#include <cstdio>

static int fails = 0, n = 0;
#define CHECK(c) do { ++n; if (!(c)) { ++fails; std::printf("FAIL %d: %s\n", __LINE__, #c); } } while (0)

// ms 동안 돌린다. key가 있으면 100 ms마다 그 문자를 보낸다(노트북 흉내).
static void spin(unsigned long ms, const char *key = "") {
  unsigned long end = g_ms + ms, next = g_ms;
  while (g_ms < end) {
    if (*key && g_ms >= next) { for (const char *c = key; *c; ++c) g_rx.push_back(*c); next += 100; }
    loop();
    g_ms += 1;
  }
}
static bool driving() { return g_dir[L1] == 1 && g_dir[R1] == 1 && g_pwm[L1] == DRIVE_PWM; }

int main() {
  setup();
  spin(300);            CHECK(!driving());               // 신호 전에는 움직이지 않는다
  spin(300, "e");       CHECK(!driving());               // '2'를 받기 전에도
  g_rx.push_back('2');
  spin(300, "e");       CHECK(!driving());               // '2'만으로는 출발하지 않고
  spin(300, "ek");      CHECK(driving());                // 'k'(가도 됨)가 와야 달린다
  for (int i = 0; i < 9; ++i) {                          // 문자마다 목표 값까지 돌고 멈춘다
    char key[2] = {(char)('a' + i), 0};
    spin(1500, key);
    CHECK(std::abs(potentiometer_Read(POT) - MIDDLE - OFFSET[i]) <= DEADBAND);
    double p = g_pot; spin(300, key); CHECK(std::abs(g_pot - p) < 0.5);
  }
  spin(200, "ej");      CHECK(!driving());               // 멈춤 · 해제
  spin(200, "ek");      CHECK(driving());
  g_left = g_right = 280;
  spin(350, "e");       CHECK(!driving());               // 초음파 안전 정지
  g_left = 0;           spin(500, "e"); CHECK(!driving());   // 한쪽을 못 읽어도 그대로
  g_left = g_right = 350; spin(500, "e"); CHECK(!driving()); // 조금 멀어져도 그대로
  g_left = g_right = 900; spin(150, "e"); CHECK(!driving()); // 비었다가 이어져야
  spin(300, "e");       CHECK(driving());                // 다시 간다
  g_left = 200; g_right = 3000; spin(350, "e"); CHECK(!driving()); // 한쪽에만 걸려도 멈춘다
  g_left = 3000; spin(500, "e"); CHECK(driving());
  g_left = 0; g_right = 100; spin(350, "e"); CHECK(!driving());
  g_right = 3000; spin(500, "e"); CHECK(driving());
  g_right = 200; spin(100, "e"); g_right = 3000; spin(300, "e"); CHECK(driving()); // 한 번 튄 값
  g_left = g_right = 3000;
  spin(400);            CHECK(driving());                // 0.5초까지는 이어 가고
  spin(300);            CHECK(!driving());               // 신호가 끊기면 멈춘다
  g_rx.push_back('z'); spin(50); CHECK(!driving());      // 모르는 문자는 신호가 아니다
  spin(200, "e");       CHECK(driving());
  g_rx.push_back('1'); spin(200, "e"); CHECK(!driving());
  g_rx.push_back('2'); spin(200, "e"); CHECK(!driving()); // 정지 뒤에도 'k'부터
  CHECK(g_tx.find("P4\n") != std::string::npos);         // 핸들 위치를 돌려준다
  std::printf("%d checks, %d failed\n", n, fails);
  return fails != 0;
}
