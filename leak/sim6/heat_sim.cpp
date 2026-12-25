// LK-2.3b8 '난방이 오래 꺼진 것 같아요'(heat_off) 기준값 모의시험 (2026-12-26)
// 모의시험입니다. 바깥 날씨·집·보일러실·보일러·TS3가 데워지는 정도는 모두 가정이고, 실물 벤치·실주택 시험은 안 했습니다.
// 펌웨어와 같은 코드: core.h HeatOff(난방 점화 찾기·heat_off 판단).
// 빌드: g++ -O2 -o heat_sim leak/sim6/heat_sim.cpp && ./heat_sim
#include "../firmware/nusu_leak2/core.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>

static const int DAYS = 90;   // 12월~2월
struct House { double set, night; bool setback; double tauH; };
struct Res { double falseN = 0, months = 0, caught = 0, tries = 0, delayH = 0, missed = 0; };

// mode 0 평소 난방 · 1 중간에 난방 끔(이틀) · 2 기름 떨어짐(보일러 멈춤, 온수도 안 나옴, 이틀) · 3 아껴 씀(낮 14℃·밤 10℃)
Res run(int seed, int mode, double R, const Cfg& c) {
  std::mt19937 rng(seed); std::normal_distribution<double> g(0, 1); std::uniform_real_distribution<double> u(0, 1);
  House h{19 + u(rng) * 3, 0, u(rng) < 0.4, 20 + u(rng) * 15};
  h.night = h.setback ? h.set - 3 : h.set;
  if (mode == 3) { h.set = 14; h.night = 10; }
  HeatOff det; Res r; r.months = DAYS / 30.0;
  double mean = -6, Th = h.set, Tr = 3, Ts3 = 5; bool burn = false; int burnMin = 0, offMin = 99;
  int offAt = -1, offEnd = -1; if (mode == 1 || mode == 2) { offAt = (20 + (int)(u(rng) * 50)) * 1440 + (int)(u(rng) * 1440); offEnd = offAt + 2 * 1440; r.tries = 1; }
  int lastAlert = -100000; bool caughtThis = false; int dhwLeft = 0, coldLeft = 0;
  for (int m = 0; m < DAYS * 1440; m++) {
    int hod = (m % 1440) / 60;
    if (m % 1440 == 0) mean = std::fmax(-18, std::fmin(8, -6 + 0.8 * (mean + 6) + g(rng) * 3.5));   // 하루 평균(겨울, 평창 근처 가정)
    double Tout = mean + 5 * std::sin(2 * M_PI * ((m % 1440) / 1440.0 - 0.375)) + g(rng) * 0.3;     // 낮 3시 최고, 새벽 최저
    bool off = offAt >= 0 && m >= offAt && m < offEnd;
    double sp = (hod >= 23 || hod < 6) ? h.night : h.set;
    // 보일러(온도조절기 ±0.5℃, 최소 8분 켜짐·10분 꺼짐)
    if (off) burn = false;
    else if (burn) { burnMin++; if (Th > sp + 0.5 && burnMin >= 8) { burn = false; offMin = 0; } }
    else { offMin++; if (Th < sp - 0.5 && offMin >= 10) { burn = true; burnMin = 0; } }
    // 물 사용: 하루 8번쯤(그중 절반 온수), 1~5분
    bool dhw = false, cold = false;
    if (dhwLeft > 0) { dhwLeft--; dhw = true; } else if (coldLeft > 0) { coldLeft--; cold = true; }
    else if (hod >= 6 && hod < 22 && u(rng) < 8.0 / (16 * 60)) { if (u(rng) < 0.5) dhwLeft = 1 + (int)(u(rng) * 5); else coldLeft = 1 + (int)(u(rng) * 5); }
    bool hotOk = !(mode == 2 && off);   // 기름이 떨어지면 온수도 안 데워짐
    // 집·보일러실·TS3 (1분 단위)
    Th += ((Tout - Th) / (h.tauH * 60)) + (burn ? 3.0 / 60 : 0);
    Tr += (Tout - Tr) / (6 * 60.0) + (Th - Tr) / (12 * 60.0) + (burn ? 1.5 / 60 : 0);
    double tgt = (dhw && hotOk) ? 45 : burn ? Tr + R : Tr; double tau = (dhw && hotOk) ? 1.5 : burn ? 5 : 20;
    Ts3 += (tgt - Ts3) / tau;
    float t2 = (float)(Tr - 1 + g(rng) * 0.2), th3 = (float)(Ts3 + g(rng) * 0.3);
    bool fire = false;
    for (int s = 0; s < 60; s += 60) fire = det.step(c, (uint32_t)(1000000 + m * 60 + s), th3, t2, dhw || cold, false);
    if (fire && m - lastAlert >= 12 * 60) {
      lastAlert = m;
      bool real = mode == 3 || (offAt >= 0 && m >= offAt && m < offEnd + 6 * 60);
      if (offAt >= 0 && m >= offAt && m < offEnd + 6 * 60) { if (!caughtThis) { caughtThis = true; r.caught = 1; r.delayH = (m - offAt) / 60.0; } }
      else if (!real) r.falseN++;
      else r.falseN += 0;   // mode 3: 실제로 추운 집(아래에서 따로 셈)
      if (mode == 3) r.caught += 1;
    }
  }
  if (r.tries && !caughtThis) r.missed = 1;
  return r;
}

int main() {
  printf("LK-2.3b8 '난방 오래 꺼짐'(heat_off) 기준값 모의시험 (2026-12-26)\n");
  printf("모의시험입니다. 날씨(겨울 하루 평균 -18~+8℃, 일교차 10℃)·집(열 식는 시간 20~35시간, 설정 19~22℃, 40%%는 밤 3℃ 낮춤)·\n");
  printf("보일러실(바깥과 집 사이)·TS3(보일러 온수 출구 배관: 온수 쓸 때 45℃, 난방 점화 때 보일러실보다 R℃ 높아짐)은 모두 가정입니다.\n");
  printf("집 40곳 × 90일(12~2월). 실물 벤치·실주택 시험 대기.\n\n");
  auto table = [&](double R, double rise) {
    printf("== TS3가 난방 점화 때 %.0f℃ 오른다고 할 때, 점화로 보는 상승 %.0f℃ ==\n", R, rise);
    printf("   기준(점화 없이 이어진 시간 · TS2 밑)   평소 난방 헛알림(집당 월)   난방 끔 잡음(평균 몇 시간 뒤)   기름 떨어짐 잡음(평균)\n");
    for (int H : {4, 6, 8, 12}) for (double T2 : {3.0, 5.0, 8.0}) {
      Cfg c; c.heatOffSec = H * 3600; c.heatOffT2 = (float)T2; c.heatRise = (float)rise;
      double fa = 0, mo = 0, c1 = 0, d1 = 0, c2 = 0, d2 = 0; int N = 40;
      for (int k = 0; k < N; k++) {
        Res a = run(100 + k, 0, R, c); fa += a.falseN; mo += a.months;
        Res b = run(200 + k, 1, R, c); c1 += b.caught; d1 += b.delayH * b.caught; 
        Res d = run(300 + k, 2, R, c); c2 += d.caught; d2 += d.delayH * d.caught;
      }
      printf("   %2d시간 · %.0f℃ 밑                       %5.2f                     %2.0f/%d (%.1f시간)               %2.0f/%d (%.1f시간)\n",
             H, T2, fa / mo, c1, N, c1 ? d1 / c1 : 0, c2, N, c2 ? d2 / c2 : 0);
    }
  };
  table(12, 6);
  printf("\n== TS3 반응이 작을 때(추천 기준 8시간·5℃ 밑·상승 6℃) ==\n");
  for (double R : {3.0, 5.0, 8.0, 12.0}) {
    Cfg c; double fa = 0, mo = 0, c1 = 0; int N = 40;
    for (int k = 0; k < N; k++) { Res a = run(100 + k, 0, R, c); fa += a.falseN; mo += a.months; c1 += run(200 + k, 1, R, c).caught; }
    printf("   TS3가 점화 때 %2.0f℃ 오름: 평소 난방 헛알림 집당 월 %.2f번 · 난방 끔 잡음 %.0f/%d\n", R, fa / mo, c1, N);
  }
  printf("\n== 난방을 아껴 쓰는 집(낮 14℃·밤 10℃, 추천 기준) ==\n");
  { Cfg c; double n = 0, mo = 0; int N = 40; for (int k = 0; k < N; k++) { Res a = run(400 + k, 3, 12, c); n += a.caught; mo += a.months; }
    printf("   heat_off 알림 집당 월 %.1f번 (실제로 추운 집이라 헛알림은 아니지만, 이 집엔 '평소'일 수 있음)\n", n / mo); }
}
