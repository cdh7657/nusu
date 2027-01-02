// LK-2.3b8 내장형 보충수통 보일러 보충수 판정 모의시험 (2027-01-02)
// 모의시험입니다. 생활 물 사용·보충수(횟수·길이·세기)·난방 점화 때 TS3 반응·유량센서 시동 유량은 모두 가정이고, 실물 벤치·실주택 시험은 안 했습니다.
// 펌웨어와 같은 코드: core.h Core(F2 흐름을 보충수/온수로 가르고, 평소의 2배면 heat_leak). 잠금 시험은 끄고 봄(밸브는 늘 열림).
// 빌드: g++ -O2 -o makeup_sim leak/sim8/makeup_sim.cpp && ./makeup_sim
#include "../firmware/nusu_leak2/core.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>

static const int DAYS = 60, LEAK_DAY = 35;
struct Var { const char* name; bool tsRule; float thRise; bool freeze; bool d3; };
struct Res { double falseAl = 0, months = 0, det = 0, delay = 0, mkTrue = 0, mkSeen = 0, mkWrong = 0; };

// leak: 0 없음 · 1 35일부터 보충 횟수 3배 · 2 35일부터 하루 6%씩 늘어남
Res run(int seed, int leak, double blind, double R, const Var& v) {
  std::mt19937 rng(seed); std::uniform_real_distribution<double> U(0, 1);
  Core core; core.c.testEverySec = 2000000000u; core.c.mkTsRule = v.tsRule; core.c.mkThRise = v.thRise; core.c.mkFreeze = v.freeze; core.c.mk3Day = v.d3;
  double lam = 0.5 + 1.5 * U(rng);            // 평소 보충 하루 0.5~2번(집마다)
  double mkRate = 0.4 + 1.6 * U(rng);         // 보충 세기 분당 0.4~2.0L(부자 밸브, 집마다)
  const uint32_t T0 = 1767225600u;            // 2026-01-01 00:00 (UTC를 현지로 씀)
  double th = 15; int mkLeft = 0, useLeft = 0; double useQ = 0; bool useHot = false; bool heatBurn = false; int burnLeft = 0, burnGap = 0;
  Res r; r.months = (LEAK_DAY - 1) / 30.0; bool detected = false;
  for (int d = 0; d < DAYS; d++) {
    double mult = 1; if (d >= LEAK_DAY) mult = leak == 1 ? 3.0 : leak == 2 ? std::pow(1.06, d - LEAK_DAY + 1) : 1.0;
    for (int s = 0; s < 86400; s++) {
      uint32_t t = T0 + d * 86400u + s; int hod = s / 3600;
      Sig sg[2]; int ns = 0;
      // 생활 물 사용(낮 하루 25번쯤, 절반 온수). 수전 열림 파형은 90%만 잡힌다고 가정
      if (useLeft > 0) { if (--useLeft == 0) { sg[ns++] = Sig{SIG_CLOSE, 0, 0.1f, 50}; } }
      else if (hod >= 6 && hod < 23 && U(rng) < 25.0 / (17 * 3600)) {
        useLeft = 10 + (int)(U(rng) * 110); useQ = 2 + U(rng) * 5; useHot = U(rng) < 0.5; if (U(rng) < 0.9) sg[ns++] = Sig{SIG_OPEN, 0, 0.1f, 50}; }
      // 보충수(신호 없음)
      if (mkLeft > 0) mkLeft--;
      else if (U(rng) < lam * mult / 86400.0) { mkLeft = 20 + (int)(U(rng) * 40); r.mkTrue++; if (mkRate >= blind) r.mkSeen += 0; }
      // 난방 점화(겨울): 40~70분마다 10~20분
      if (burnLeft > 0) { if (--burnLeft == 0) { heatBurn = false; burnGap = 2400 + (int)(U(rng) * 1800); } }
      else if (--burnGap <= 0) { heatBurn = true; burnLeft = 600 + (int)(U(rng) * 600); }
      double qHot = (useLeft > 0 && useHot) ? useQ : 0, qCold = (useLeft > 0 && !useHot) ? useQ : 0, qMk = mkLeft > 0 ? mkRate : 0;
      double tgt = qHot >= 2 ? 45 : heatBurn ? 15 + R : 15, tau = qHot >= 2 ? 20 : heatBurn ? 300 : 300;
      th += (tgt - th) / tau;
      auto seen = [&](double q) { return q >= blind ? q : 0.0; };
      Inputs in{}; in.t = t; in.hour = (uint8_t)hod; in.q = (float)seen(qHot + qCold + qMk); in.q2 = (float)seen(qHot + qMk);
      in.p = (float)(3.0 - 0.02 * (qHot + qCold + qMk)); in.tc = 10; in.th = (float)th; in.t2 = 8; in.away = false; in.trickle = false; in.trickleLpm = 0;
      in.cmdOpen = in.cmdTest = in.ack = in.cmdClose = false;
      uint32_t kt = core.mkKindT; uint8_t kk = core.mkKind;
      Out o = core.step(in, sg, ns);
      if (core.mkKindT != kt) { if (core.mkKind == 1) { r.mkSeen++; } (void)kk; }
      for (int i = 0; i < o.na; i++) if (o.alerts[i] == AL_HEAT_LEAK) {
        if (d < LEAK_DAY || leak == 0) { if (d >= 0) r.falseAl++; }
        else if (!detected) { detected = true; r.det = 1; r.delay = d - LEAK_DAY + s / 86400.0; }
      }
    }
  }
  if (leak == 0) r.months = DAYS / 30.0;
  return r;
}

int main() {
  printf("LK-2.3b8 내장형 보충수통 보일러 보충수 판정 모의시험 (2027-01-02)\n");
  printf("모의시험입니다. 평소 보충 하루 0.5~2번·20~60초·분당 0.4~2.0L, 생활 물 사용 하루 25번(절반 온수, 수전 파형 90%%만 잡힘),\n");
  printf("난방 점화 40~70분마다 10~20분, 누수는 35일째부터(보충 3배 / 하루 6%%씩 늘어남) 모두 가정. 잠금 시험은 끄고 봄. 집 8곳 × 60일.\n\n");
  Var vs[] = {{"b8 이전(그대로)", false, 3, false, false}, {"TS3 3℃만", true, 3, false, false}, {"TS3 8℃만", true, 8, false, false},
              {"TS3 8℃ + 3일 합", true, 8, false, true}, {"TS3 8℃ + 3일 합 + 평소 지키기(추천)", true, 8, true, true}};
  for (double blind : {0.8, 0.3}) for (double R : {0.0, 12.0}) {
    printf("== F2 센서 %s(분당 %.1fL 밑 못 봄) · 난방 점화 때 TS3 %+.0f℃ ==\n", blind > 0.5 ? "YF-B1" : "저유량 센서(가정)", blind, R);
    for (auto& v : vs) {
      double fa = 0, mo = 0, d1 = 0, dl1 = 0, d2 = 0, dl2 = 0, mt = 0, ms = 0; int N = 8;
      for (int h = 0; h < N; h++) {
        Res a = run(500 + h, 0, blind, R, v); fa += a.falseAl; mo += a.months; mt += a.mkTrue; ms += a.mkSeen;
        Res b = run(600 + h, 1, blind, R, v); d1 += b.det; dl1 += b.delay * b.det; fa += b.falseAl; mo += b.months;
        Res c = run(700 + h, 2, blind, R, v); d2 += c.det; dl2 += c.delay * c.det; fa += c.falseAl; mo += c.months;
      }
      printf("  %-30s 보충수로 센 것 %4.0f(실제 %4.0f) · 헛알림 집당 월 %.2f · 3배 누수 잡음 %.0f/%d(평균 %.1f일) · 천천히 느는 누수 잡음 %.0f/%d(평균 %.1f일)\n",
             v.name, ms, mt, fa / mo, d1, N, d1 ? dl1 / d1 : 0, d2, N, d2 ? dl2 / d2 : 0);
    }
  }
}
