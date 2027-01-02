// LK-2.3b8 보충 방식(자동/수동/모름) 설치 항목 모의시험 (2027-01-02)
// 모의시험입니다. 손 보충 간격·길이·세기, 자동 보충, 생활 물 사용, 잠긴 동안 압력(보일러 쪽으로 빠지면 1.5bar 근처에서 멈춤)은 모두 가정입니다.
// 펌웨어와 같은 코드: core.h Core(잠금 시험·F2 판정·heat_leak). 실물 벤치·실주택 시험 대기.
// 빌드: g++ -O2 -o manual_sim leak/sim9/manual_sim.cpp && ./manual_sim
#include "../firmware/nusu_leak2/core.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <string>

static const int DAYS = 60, LEAK_DAY = 35;
struct Res { int fills = 0, cut = 0, cutSec = 0, closes = 0, falseHeat = 0, det = 0, unexpl = 0, openAlert = 0; double delay = 0; std::string guess; };

// house 0: 손 보충 집 · 1: 자동 보충 집(내장 통) / leak: 35일부터 손 보충 매일(수동) 또는 보충 3배(자동)
Res run(int seed, int house, int mode, bool leak) {
  std::mt19937 rng(seed); std::uniform_real_distribution<double> U(0, 1);
  Core core; core.c.mkMode = (uint8_t)mode;
  const uint32_t T0 = 1767225600u; Res r;
  bool valve = true; double p = 3.0; int useLeft = 0; double useQ = 0; bool useHot = false; double th = 15;
  int fillLeft = 0; double fillQ = 0; int nextFill = (int)((3 + U(rng) * 10) * 86400); int openDay = 10 + (int)(U(rng) * 20) , openAt = -1;
  int mkLeft = 0; double lam = 0.5 + 1.5 * U(rng), mkRate = 1.0 + U(rng);
  bool detected = false; bool inFillCut = false;
  for (int d = 0; d < DAYS; d++) for (int s = 0; s < 86400; s++) {
    int tt = d * 86400 + s; uint32_t t = T0 + tt; int hod = s / 3600;
    Sig sg[2]; int ns = 0;
    if (useLeft > 0) { if (--useLeft == 0) sg[ns++] = Sig{SIG_CLOSE, 0, 0.1f, 50}; }
    else if (hod >= 6 && hod < 23 && U(rng) < 25.0 / (17 * 3600)) { useLeft = 10 + (int)(U(rng) * 110); useQ = 2 + U(rng) * 5; useHot = U(rng) < 0.5; if (U(rng) < 0.9) sg[ns++] = Sig{SIG_OPEN, 0, 0.1f, 50}; }
    // 손 보충(낮에만): 평소 1~3주마다, 누수면 35일부터 매일. 1~5분(20%는 5~10분), 분당 3~6L. 한 번은 밸브를 40분 열어 둠
    if (house == 0) {
      if (fillLeft > 0) fillLeft--;
      else if (tt >= nextFill && hod >= 9 && hod < 20) {
        fillLeft = U(rng) < 0.2 ? 300 + (int)(U(rng) * 300) : 60 + (int)(U(rng) * 240); fillQ = 3 + U(rng) * 3; r.fills++;
        nextFill = tt + (int)(((leak && d >= LEAK_DAY) ? (0.7 + U(rng) * 0.6) : (7 + U(rng) * 14)) * 86400);
      } else if (d == openDay && hod == 14 && openAt < 0) { openAt = tt; fillLeft = 2400; fillQ = 0.9; }
    } else {
      if (mkLeft > 0) mkLeft--;
      else if (U(rng) < lam * ((leak && d >= LEAK_DAY) ? 3 : 1) / 86400.0) mkLeft = 20 + (int)(U(rng) * 40);
    }
    double qHot = (useLeft > 0 && useHot) ? useQ : 0, qCold = (useLeft > 0 && !useHot) ? useQ : 0;
    double qB = house == 0 ? (fillLeft > 0 ? fillQ : 0) : (mkLeft > 0 ? mkRate : 0);
    double q1 = 0, q2 = 0;
    if (valve) { q1 = qHot + qCold + qB; q2 = qHot + qB; p = 3.0 - 0.02 * q1; }
    else {   // 잠김: 물이 안 들어옴. 보일러 쪽으로 빠지면 1.5bar 근처에서 멈춤, 수전을 열면 빠르게 떨어짐
      if (useLeft > 0) p += (0.3 - p) / 2.0; else if (qB > 0) p += (1.5 - p) / 20.0;
      if (house == 0 && fillLeft > 0) { if (!inFillCut) { inFillCut = true; r.cut++; } r.cutSec++; }
    }
    if (house == 0 && fillLeft == 0) inFillCut = false;
    double tgt = qHot >= 2 && valve ? 45 : 15; th += (tgt - th) / (qHot >= 2 ? 20.0 : 300.0);
    auto seen = [](double q) { return q >= 0.8 ? q : 0.0; };
    Inputs in{}; in.t = t; in.hour = (uint8_t)hod; in.q = (float)seen(q1); in.q2 = (float)seen(q2); in.p = (float)p; in.tc = 10; in.th = (float)th; in.t2 = 8;
    Out o = core.step(in, sg, ns);
    if (o.act == ACT_CLOSE) { valve = false; r.closes++; } else if (o.act == ACT_OPEN) { valve = true; }
    if (!valve) core.closeDone((float)p);
    for (int i = 0; i < o.na; i++) {
      int a = o.alerts[i];
      if (a == AL_UNEXPLAINED) r.unexpl++;
      if (a == AL_HEAT_LEAK) {
        if (house == 0 && openAt >= 0 && tt >= openAt && tt < openAt + 2400) r.openAlert = 1;
        else if (leak && d >= LEAK_DAY) { if (!detected) { detected = true; r.det = 1; r.delay = (tt - LEAK_DAY * 86400) / 86400.0; } }
        else r.falseHeat++;
      }
    }
  }
  r.guess = core.mkGuess(T0 + DAYS * 86400u);
  return r;
}

int main() {
  printf("LK-2.3b8 보충 방식(자동/수동/모름) 모의시험 (2027-01-02)\n");
  printf("모의시험입니다. 손 보충 평소 1~3주마다 1~5분(20%%는 5~10분)·분당 3~6L, 누수면 35일째부터 매일, 집마다 한 번 보충 밸브를 40분 열어 둠(분당 0.9L).\n");
  printf("자동 보충 집은 하루 0.5~2번·20~60초·분당 1~2L. 생활 물 사용 하루 25번. F2는 YF-B1(분당 0.8L 밑 못 봄). 잠금 시험은 펌웨어 그대로. 집 8곳 × 60일.\n\n");
  const char* MN[3] = {"자동으로 설정", "수동으로 설정", "모름으로 설정"};
  for (int house : {0, 1}) {
    printf("== %s ==\n", house == 0 ? "손 보충 보일러 집" : "자동 보충(내장 통) 보일러 집");
    for (int mode : {0, 1, 2}) {
      int fills = 0, cut = 0, cutSec = 0, fh = 0, det = 0, un = 0, oa = 0, gA = 0, gM = 0, gU = 0; double dl = 0; int N = 8;
      for (int h = 0; h < N; h++) for (int lk : {0, 1}) {
        Res x = run(900 + h * 7 + lk, house, mode, lk);
        fills += x.fills; cut += x.cut; cutSec += x.cutSec; fh += x.falseHeat; un += x.unexpl; oa += x.openAlert;
        if (lk) { det += x.det; dl += x.delay * x.det; }
        if (!lk) { if (x.guess == "auto") gA++; else if (x.guess == "manual") gM++; else gU++; }
      }
      double mo = N * 2 * (DAYS / 30.0);
      printf("  %-12s", MN[mode]);
      if (house == 0) printf(" 손 보충 %3d번 중 잠금 시험에 끊긴 것 %2d번(%4d초) · 밸브 열어 둠 알림 %d/%d ·", fills, cut, cutSec, oa, N * 2);
      printf(" 난방배관 헛알림 집당 월 %.2f · 누수 잡음 %d/%d(평균 %.1f일) · 설명 안 되는 흐름 알림 %d번 · 60일 뒤 짐작 자동 %d·수동 %d·모름 %d\n",
             fh / mo, det, N, det ? dl / det : 0, un, gA, gM, gU);
    }
  }
}
