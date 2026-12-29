// 시험용 가짜 Car_Library · Arduino — 모터 명령에 따라 가변저항 값이 움직인다.
#pragma once
#include <cmath>
#include <cstdlib>
#include <deque>
#include <string>
#define A15 69
#define OUTPUT 1
#define INPUT 0
#define min(a, b) ((a) < (b) ? (a) : (b))      // 아두이노의 min
static unsigned long g_ms = 0;
static double g_pot = 124;                     // 핸들 위치
static int g_dir[16] = {0}, g_pwm[16] = {0};   // 모터(첫 핀)마다 방향 · 세기
static long g_left = 3000, g_right = 3000;     // 초음파 값 [mm]
static std::deque<char> g_rx;
static std::string g_tx;
struct FakeSerial {
  void begin(long) {}
  int available() { return (int)g_rx.size(); }
  int read() { char c = g_rx.front(); g_rx.pop_front(); return c; }
  void print(char c) { g_tx += c; }
  void println(int v) { g_tx += std::to_string(v) + "\n"; }
} Serial;
inline void pinMode(int, int) {}
inline unsigned long millis() { return g_ms; }
inline void delay(unsigned long ms) {
  g_ms += ms;
  g_pot += g_dir[7] * g_pwm[7] / 255.0 * 0.08 * ms;   // 최대 세기에서 80칸/s
}
inline int potentiometer_Read(int) { return (int)std::lround(g_pot); }
inline long ultrasonic_distance(int trig, int) { return trig == 8 ? g_left : g_right; }
inline void motor_forward(int a, int, int p) { g_dir[a] = 1; g_pwm[a] = p; }
inline void motor_backward(int a, int, int p) { g_dir[a] = -1; g_pwm[a] = p; }
inline void motor_hold(int a, int) { g_dir[a] = 0; g_pwm[a] = 0; }
