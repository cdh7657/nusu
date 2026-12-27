// LK-2.3b8 수격 기록(수전 닫힐 때 최고 압력·횟수·범위 넘음) 모의시험 (2026-12-27)
// 모의시험입니다. 배관·수전 모형은 sim4(12/18)와 같은 가정이고, 센서 응답·ADC 범위·잡음도 가정입니다. 실물 벤치·실주택 대기.
// 펌웨어와 같은 코드: core.h SigDetector(닫힘 파형 찾기), snip.h snipPeak(원본 최고값)·snipCut(3초 조각).
// 빌드: g++ -O2 -o hammer_sim leak/sim7/hammer_sim.cpp && ./hammer_sim
#include "../firmware/nusu_leak2/core.h"
#include "../firmware/nusu_leak2/snip.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <algorithm>

static const int FS = 4000, RING = 40000;
struct Tap { const char* name; int type; double lenM, kv; };
static const Tap TAPS[6] = {{"A 볼밸브 가까이", 0, 0.4, 0.25}, {"B 볼밸브 멀리", 0, 1.2, 0.25}, {"C 가로꼭지 가까이", 1, 0.4, 0.10},
                            {"D 가로꼭지 멀리", 1, 1.2, 0.10}, {"E 호스 반쯤", 2, 1.8, 0.08}, {"F 볼밸브 탁 잠금(0.015초)", 3, 0.4, 0.25}};
struct Pipe {   // sim4와 같은 모형(가정)
  double I0 = 0.40, R0 = 15, CS = 2.0e-4, RL = 8.0, I1, R1, CT, q0 = 0, q1 = 0, pS, pT, lastQ = 0;
  void init(const Tap& t, double ps) { I1 = 0.057 * t.lenM + 0.01; R1 = 3.0 * t.lenM + 0.5; CT = 3.5e-5 * t.lenM + 1e-5; pS = pT = ps; q0 = q1 = 0; }
  double step(double ps, double kv, double dt) {
    for (int k = 0; k < 4; k++) { double h = dt / 4, qo = kv * std::sqrt(std::max(pT, 0.0));
      q0 += h * (ps - pS - R0 * q0 * std::fabs(q0) - RL * q0) / I0; q1 += h * (pS - pT - R1 * q1 * std::fabs(q1) - RL * q1) / I1;
      pS += h * (q0 - q1) / CS; pT += h * (q1 - qo) / CT; lastQ = qo; }
    return pS;
  }
};
static double openFrac(int type, double x) { x = std::min(1.0, std::max(0.0, x)); return (type == 0 || type == 3) ? x * x : x; }

struct One { bool found = false; double truePk = 0, sensPk = 0, fwPk = NAN, snipPk = NAN, p0 = 0; bool over = false; };

// 열고 4초 뒤 닫음. tauMs: 센서 응답(1차 지연), clampBar: 센서·ADC가 더 못 올라가는 값
One runOnce(const Tap& T, bool fast, double ps, double tauMs, double clampBar, std::mt19937& rng) {
  std::normal_distribution<double> N01(0, 1); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  Pipe pipe; pipe.init(T, ps); SigDetector sd; sd.openThr = sd.closeThr = 0.012f;
  std::vector<int16_t> ring(RING); uint32_t ringN = 0; double acc4 = 0; int n4 = 0; double sens = ps;
  double tOpen = T.type == 3 ? 0.06 : T.type == 0 ? (fast ? 0.06 : 0.50) : T.type == 1 ? (fast ? 0.25 : 1.5) : (fast ? 0.20 : 1.2);
  tOpen *= U(0.75, 1.25); double tClose = T.type == 3 ? 0.015 : tOpen * U(0.8, 1.2);
  double ext = T.type == 1 ? U(0.85, 1.0) : T.type == 2 ? U(0.45, 0.55) : U(0.95, 1.0);
  const double T0 = 2.0, HOLD = 4.0, TEND = T0 + HOLD + tClose + 3.0;
  One r; uint32_t closeTrig = 0; bool haveClose = false;
  for (int s = 0; s < (int)(TEND * FS); s++) {
    double t = (double)s / FS, x = 0;
    if (t >= T0 && t < T0 + HOLD) x = (t - T0) / tOpen; else if (t >= T0 + HOLD) x = 1.0 - (t - T0 - HOLD) / tClose;
    double p = pipe.step(ps, T.kv * ext * openFrac(T.type, x), 1.0 / FS);
    if (t > T0 + HOLD - 0.1) r.truePk = std::max(r.truePk, p);
    sens += (p - sens) * (1.0 - std::exp(-(1000.0 / FS) / tauMs));                 // 센서 응답
    if (t > T0 + HOLD - 0.1) r.sensPk = std::max(r.sensPk, sens);
    double meas = std::min(clampBar, sens + 0.008 * N01(rng)); meas = std::round(meas / 0.0044) * 0.0044;   // 잡음 8mbar, ADC 한 칸 4.4mbar
    ring[ringN % RING] = (int16_t)std::lrint(std::max(-32768.0, std::min(32767.0, meas * 2000))); ringN++;
    acc4 += meas; if (++n4 == 4) { sd.feed(ringN / 4, (float)(acc4 / 4)); acc4 = 0; n4 = 0;
      for (int i = 0; i < sd.nout; i++) if (sd.out[i].type == SIG_CLOSE && !haveClose && t > T0 + HOLD - 0.2) { haveClose = true; closeTrig = sd.out[i].tMs * 4; }
      sd.nout = 0; }
    if (haveClose && !r.found && ringN >= closeTrig + FS * 2) {   // 펌웨어 hmService와 같은 창: 닫힘 0.1초 전~2초 뒤
      int16_t pk; uint32_t at;
      if (snipPeak(ring.data(), RING, ringN, closeTrig - FS / 10, FS * 21 / 10, pk, at)) {
        r.found = true; r.fwPk = pk / 2000.0; r.over = r.fwPk >= 11.8;
        r.p0 = snipMean(ring.data(), RING, ringN, closeTrig - FS / 2, FS * 4 / 10, 0.0005f);
        { double m = -1e9; uint32_t st = closeTrig - FS / 10; st -= st % 4;   // 3초 조각과 같은 4개 평균(1,000회/초)의 최고
          for (uint32_t k = st; k + 4 <= closeTrig + FS * 2; k += 4) { double a = 0; for (int j = 0; j < 4; j++) a += ring[(k + j) % RING]; m = std::max(m, a / 4); }
          r.snipPk = m / 2000.0; }
      }
    }
  }
  return r;
}

int main() {
  printf("LK-2.3b8 수격 기록 모의시험 (2026-12-27)\n");
  printf("모의시험입니다. 배관·수전 모형(sim4와 같음), 센서 응답(1차 지연), 센서·ADC 위쪽 한계 12.2bar, 잡음 8mbar는 가정입니다. 실물 벤치·실주택 대기.\n");
  printf("값: 실제 최고(배관 속 압력) / 센서가 낸 최고 / 펌웨어 기록(원본 4,000회/초) / 3초 조각(1,000회/초 평균)의 최고. 수전·조건마다 20번 평균\n\n");
  std::mt19937 rng(7);
  for (double tau : {0.5, 2.0}) {
    printf("== 센서 응답 %.1fms ==\n", tau);
    for (double ps : {2.0, 3.0, 5.0}) {
      printf(" 공급 %.0fbar\n", ps);
      for (int ti = 0; ti < 6; ti++) for (int fast = 1; fast >= 0; fast--) {
        if (ti == 5 && !fast) continue;
        double a = 0, b = 0, c = 0, d = 0, e = 0; int found = 0, over = 0, N = 20;
        for (int k = 0; k < N; k++) { One o = runOnce(TAPS[ti], fast, ps, tau, 12.2, rng); a += o.truePk; b += o.sensPk; if (o.found) { found++; c += o.fwPk; d += o.snipPk; over += o.over; } }
        printf("   %-24s %s: 잡힘 %2d/%d · 실제 %5.2f · 센서 %5.2f · 기록 %5.2f · 조각 %5.2f bar · 범위 넘음 %d\n", TAPS[ti].name, ti == 5 ? "    " : fast ? "세게" : "천천히",
               found, N, a / N, b / N, found ? c / found : NAN, found ? d / found : NAN, over);
      }
    }
  }
  printf("\n== 범위 넘음 흉내: 센서·ADC 위쪽 한계를 일부러 낮춰(4bar·6bar) 같은 수격을 잼(공급 3bar, A 세게·F) ==\n");
  for (double cl : {4.0, 6.0}) for (int ti : {0, 5}) {
    int found = 0, over = 0, N = 20; double c = 0;
    for (int k = 0; k < N; k++) { One o = runOnce(TAPS[ti], true, 3.0, 0.5, cl, rng); if (o.found) { found++; c += o.fwPk; over += o.fwPk >= cl - 0.05; } }
    printf("   한계 %.0fbar · %-24s: 잡힘 %d/%d · 기록 평균 %.2f bar · 한계에 붙은 것(범위 넘음으로 셀 것) %d\n", cl, TAPS[ti].name, found, N, c / std::max(1, found), over);
  }
}
