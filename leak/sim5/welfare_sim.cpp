// LK-2.3b7 복지 안부 확인 받침 모의시험 (2026-12-23)
// 모의시험입니다. 생활 모형·와이파이 끊김·서버 판단 규칙은 모두 가정이고, 실물 벤치·실주택 시험은 안 했습니다.
// 장치가 서버에 무엇을 언제 올리느냐(b6 그대로 / b7 보탬)에 따라 서버의 '평소 물 사용 흐름' 판단이 어떻게 달라지는지 봅니다.
// 서버 규칙(가정): 30분 칸마다 '그 칸에 물을 쓰기 시작한 날의 비율' P를 배우고, 마지막 사용 뒤 지난 칸들의 P 합이
//   K(기본 3.0)를 넘으면 연락 흐름 시작. 장치 상태가 25분 넘게 안 오면 판단 멈춤(끊김).
//   연락 흐름: 0분 본인 알림 → 30분 본인 전화(문자) → 60분 보호자 1순위 → 75분 2순위. 물 사용이 서버에 닿으면 멈춤.
// 빌드: g++ -O2 -o welfare_sim leak/sim5/welfare_sim.cpp && ./welfare_sim
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <random>
#include <algorithm>
using namespace std;

static const int DAY = 86400, DAYS = 120, LEARN = 14;
struct Use { int t0, dur; bool sig; bool person; };

struct World {
  vector<Use> uses;              // 실제 흐름(사람 + 변기 샘)
  vector<char> wifi, power;      // 초마다 1=정상
  vector<pair<int,int>> collapse;// 사람이 쓰러져 물을 안 쓰는 구간
};

static mt19937 rng;
static double U() { return uniform_real_distribution<double>(0, 1)(rng); }
static double N(double m, double s) { return normal_distribution<double>(m, s)(rng); }

World makeWorld(unsigned seed, double outPerDay, int nCollapse, bool flapper) {
  rng.seed(seed); World w; int T = DAYS * DAY;
  w.wifi.assign(T, 1); w.power.assign(T, 1);
  // 쓰러짐(시험 기간): 낮·밤 아무 때나, 찾을 때까지 12시간 물 사용 없음
  for (int k = 0; k < nCollapse; k++) {
    int d = LEARN + 2 + (int)((DAYS - LEARN - 4) * (k + U() * 0.6) / nCollapse);
    int t = d * DAY + (int)(U() * DAY); w.collapse.push_back({t, t + 12 * 3600});
  }
  auto down = [&](int t) { for (auto& c : w.collapse) if (t >= c.first && t < c.second) return true; return false; };
  // 생활(가정): 기상 6:30±40분, 취침 22:00±40분, 낮엔 평균 1.6시간마다 한 번, 밤에 0~2번 화장실, 낮잠 날 30%
  for (int d = 0; d < DAYS; d++) {
    double wake = N(6.5, 0.67), bed = N(22.0, 0.67); int base = d * DAY;
    auto add = [&](double h, int dur) { int t = base + (int)(h * 3600); if (t < 0 || t >= T || down(t)) return; w.uses.push_back({t, dur, true, true}); };
    add(wake, 60); add(wake + 0.05, 45);
    double h = wake + 0.3; bool nap = U() < 0.3; double napAt = N(14, 1), napLen = 1.5 + U();
    while (h < bed) { if (!(nap && h > napAt && h < napAt + napLen)) add(h, 20 + (int)(U() * 120)); h += -log(U() + 1e-9) * 1.6; }
    add(N(7.8, 0.3), 300); add(N(12.3, 0.4), 240); add(N(18.3, 0.4), 420); add(bed - 0.2, 180);
    int nn = U() < 0.3 ? 0 : U() < 0.6 ? 1 : 2; for (int i = 0; i < nn; i++) add(bed + 1 + U() * (wake + 24 - bed - 2), 60);
  }
  if (flapper)   // 변기 고무마개 샘: 40분마다 저절로 물이 참(수전 파형 없음)
    for (int t = 0; t < T; t += 2400) w.uses.push_back({t, 50, false, false});
  sort(w.uses.begin(), w.uses.end(), [](const Use& a, const Use& b) { return a.t0 < b.t0; });
  // 와이파이 끊김: 하루 outPerDay번, 길이 중앙 20분(짧게는 1분, 길게는 수 시간). 정전 2번(1시간·3시간)
  int nOut = (int)(DAYS * outPerDay);
  for (int k = 0; k < nOut; k++) { int t = (int)(U() * T); int len = (int)(60 * exp(N(log(20), 1.1))); for (int s = t; s < min(T, t + len); s++) w.wifi[s] = 0; }
  for (int k = 0; k < 2; k++) { int t = (int)((0.3 + 0.4 * k) * T); int len = (k ? 3 : 1) * 3600; for (int s = t; s < min(T, t + len); s++) w.power[s] = 0; }
  return w;
}

struct Res { int falseAlarm = 0, guardFalse = 0, extraStep = 0, missedCollapse = 0; double delaySum = 0; int caught = 0; int lostFlows = 0, lostHours = 0; int pausedMin = 0; };

// ver 6: b6(흐름은 끝날 때만, 못 올리면 버림, 10분 상태에 lastUse), 7: b7(흐름 시작 바로, 모아 두었다 다시, 오래 쉰 뒤 첫 사용에 상태 바로)
// filt: 서버가 수전 신호 없는 규칙적 작은 흐름(변기 샘)을 사람 사용에서 뺌
Res run(const World& w, int ver, double K, bool filt) {
  Res r; int T = DAYS * DAY;
  // 장치 → 서버로 닿는 '사용 시작' 시각들 (서버가 받는 시각, 사용 시각)
  vector<pair<int,int>> recv;   // (도착, 사용 시작)
  vector<char> hourGot(DAYS * 24, 0);
  // 장치 쪽 상태: 껐다 켜면 RAM 모아 둔 것 사라짐
  vector<pair<int,int>> pendQ;  // (사용 시작, 끝) 기다리는 흐름
  int lastFlowDev = -1, lastPersonDev = -1; size_t ui = 0; int lastSt = -1e9, lastStOk = -1e9; int stLastUse = -1;
  vector<int> stRecv;           // 상태 도착 시각
  vector<pair<int,int>> stUse;  // 상태가 가져온 lastUse (도착, 값)
  int bootPrev = 1; int pendH = 0;
  for (int t = 0; t < T; t++) {
    bool pw = w.power[t], net = pw && w.wifi[t];
    if (!pw) { if (bootPrev) { pendQ.clear(); pendH = 0; } bootPrev = 0; while (ui < w.uses.size() && w.uses[ui].t0 <= t) ui++; continue; }
    bootPrev = 1;
    while (ui < w.uses.size() && w.uses[ui].t0 <= t) {
      const Use& u = w.uses[ui]; bool counts = u.person || !filt;
      int gap = lastFlowDev < 0 ? 1e9 : t - lastFlowDev;
      lastFlowDev = t + u.dur;
      if (u.person) lastPersonDev = t;
      if (ver == 7) {
        if (counts) { if (net) recv.push_back({t, t}); else pendQ.push_back({t, t}); }
        if (net && gap >= 1800) { stRecv.push_back(t); stUse.push_back({t, counts ? t : lastPersonDev}); lastSt = t; }
      } else {
        int end = t + u.dur + 10;   // 흐름 끝(10초 뒤)에 올림
        if (counts) { if (end < T && w.wifi[end] && w.power[end]) recv.push_back({end, t}); else r.lostFlows++; }
      }
      ui++;
    }
    // 1시간 기록
    if (t % 3600 == 3599) { if (net) hourGot[t / 3600] = 1; else if (ver == 7) pendH++; else r.lostHours++; }
    if (ver == 7 && net) {   // 다시 붙으면 2초마다 하나씩
      if (t % 2 == 0) { if (pendH) pendH--; else if (!pendQ.empty()) { recv.push_back({t, pendQ.front().first}); pendQ.erase(pendQ.begin()); } }
    }
    if (net && t - lastSt >= 600) { lastSt = t; stRecv.push_back(t); stUse.push_back({t, (filt ? (ver == 7 ? lastPersonDev : -1) : (lastFlowDev < 0 ? -1 : min(lastFlowDev, t)))}); }
  }
  sort(recv.begin(), recv.end());
  // 서버
  const int SL = 1800, NS = DAY / SL;
  vector<int> slotDays(NS, 0); int learnDays = 0;
  vector<int> dayHit(DAYS * NS, 0); vector<int> knownSlot(DAYS * NS, 0);
  size_t ri = 0, si = 0; int lastUseKnown = -1, lastStSeen = -1e9;
  int alarmT = -1, step = 0; bool alarmIsCollapse = false;
  auto inCollapse = [&](int t) { for (auto& c : w.collapse) if (t >= c.first && t < c.second) return true; return false; };
  vector<char> collCaught(w.collapse.size(), 0);
  for (int t = 0; t < T; t += 60) {
    while (ri < recv.size() && recv[ri].first <= t) { int u = recv[ri].second; lastUseKnown = max(lastUseKnown, u); dayHit[u / SL] = 1; ri++; }
    while (si < stRecv.size() && stRecv[si] <= t) { lastStSeen = stRecv[si]; if (stUse[si].second > lastUseKnown) lastUseKnown = stUse[si].second; si++; }
    if (t % DAY == 0 && t > 0) {   // 하루 끝: 그날 칸별 사용 여부를 배움(시험 기간에도 계속, 쓰러진 날은 학습에서 뺌)
      int d = t / DAY - 1; bool bad = false; for (auto& c : w.collapse) if (c.first < (d + 1) * DAY && c.second > d * DAY) bad = true;
      if (!bad) { learnDays++; for (int s = 0; s < NS; s++) slotDays[s] += dayHit[d * NS + s]; }
    }
    if (t < LEARN * DAY) continue;
    bool online = t - lastStSeen <= 1500;
    if (!online) { r.pausedMin++; continue; }
    // 연락 흐름 중
    if (alarmT >= 0) {
      if (lastUseKnown > alarmT - 0) {   // 서버가 사용을 알게 됨 → 멈춤
        // 실제 사용은 더 일찍이었을 수 있음 → 그 사이 넘어간 단계는 쓸데없었던 것
        int el = lastUseKnown - alarmT; int stepAtUse = el < 1800 ? 1 : el < 3600 ? 2 : el < 4500 ? 3 : 4;
        if (step > stepAtUse) r.extraStep += step - stepAtUse;
        alarmT = -1; step = 0; continue;
      }
      int el = t - alarmT; int ns = el < 1800 ? 1 : el < 3600 ? 2 : el < 4500 ? 3 : 4;
      if (ns > step) { step = ns; if (step == 3 && !alarmIsCollapse) r.guardFalse++; }
      if (el > 6 * 3600) { alarmT = -1; step = 0; }
      continue;
    }
    if (lastUseKnown < 0) continue;
    double E = 0; for (int x = lastUseKnown; x < t; x += 60) E += (double)slotDays[(x % DAY) / SL] / max(1, learnDays) / 30.0;
    if (E >= K) {
      alarmT = t; step = 1; alarmIsCollapse = inCollapse(t);
      if (alarmIsCollapse) { for (size_t c = 0; c < w.collapse.size(); c++) if (t >= w.collapse[c].first && t < w.collapse[c].second && !collCaught[c]) { collCaught[c] = 1; r.caught++; r.delaySum += (t - w.collapse[c].first) / 60.0; } }
      else r.falseAlarm++;
    }
  }
  for (size_t c = 0; c < w.collapse.size(); c++) if (!collCaught[c]) r.missedCollapse++;
  return r;
}

int main() {
  printf("LK-2.3b7 복지 안부 확인 받침 모의시험 (2026-12-23)\n");
  printf("모의시험입니다. 생활 모형(1인 가구, 기상 6:30·취침 22:00 ±40분, 낮잠 날 30%%)·와이파이 끊김·서버 규칙은 가정입니다. 실물 벤치·실주택 시험 대기.\n");
  printf("%d일(처음 %d일 학습), 집 20곳 평균. 시험 기간에 집마다 쓰러짐 6번(12시간 물 사용 없음). 정전 2번(1시간·3시간).\n\n", DAYS, LEARN);
  struct Case { const char* name; double out; bool flap; bool filt; };
  Case cs[] = { {"와이파이 잘 됨(하루 0.1번 끊김)", 0.1, false, false}, {"와이파이 약함(하루 2번 끊김)", 2.0, false, false},
                {"와이파이 약함 + 변기 샘(40분마다), 서버가 안 거름", 2.0, true, false}, {"와이파이 약함 + 변기 샘, 서버가 수전 신호 없는 흐름 거름", 2.0, true, true} };
  for (auto& c : cs) {
    printf("== %s ==\n", c.name);
    for (int ver : {6, 7}) {
      double fa = 0, gf = 0, ex = 0, miss = 0, dl = 0, cg = 0, lf = 0, lh = 0, pm = 0; int H = 20;
      for (int h = 0; h < H; h++) { World w = makeWorld(1000 + h, c.out, 6, c.flap); Res r = run(w, ver, 3.0, c.filt);
        fa += r.falseAlarm; gf += r.guardFalse; ex += r.extraStep; miss += r.missedCollapse; dl += r.delaySum; cg += r.caught; lf += r.lostFlows; lh += r.lostHours; pm += r.pausedMin; }
      double months = (DAYS - LEARN) / 30.0 * H;
      printf("  b%d: 쓰러짐 잡음 %.0f/%d (평균 %.0f분 뒤) · 헛 연락 시작 월 %.1f번 · 그중 보호자까지 간 것 월 %.2f번 · 이미 물 썼는데 넘어간 단계 %.0f번 · 잃은 흐름 기록 %.0f개 · 잃은 1시간 기록 %.0f개 · 끊김으로 판단 멈춘 시간 집당 월 %.1f시간\n",
             ver, cg, H * 6, cg ? dl / cg : 0, fa / months, gf / months, ex, lf, lh, pm / 60.0 / months);
    }
  }
  printf("\n== 서버 기준 K(평소라면 물을 썼을 횟수 합) 바꿔 보기 · b7 · 와이파이 잘 됨 ==\n");
  for (double K : {1.5, 2.0, 3.0, 4.0}) {
    double fa = 0, gf = 0, dl = 0, cg = 0; int H = 20;
    for (int h = 0; h < H; h++) { World w = makeWorld(1000 + h, 0.1, 6, false); Res r = run(w, 7, K, false); fa += r.falseAlarm; gf += r.guardFalse; dl += r.delaySum; cg += r.caught; }
    double months = (DAYS - LEARN) / 30.0 * H;
    printf("  K %.1f: 쓰러짐 잡음 %.0f/%d (평균 %.0f분 뒤) · 헛 연락 시작 월 %.1f번 · 보호자까지 간 헛 연락 월 %.2f번\n", K, cg, H * 6, cg ? dl / cg : 0, fa / months, gf / months);
  }
  printf("\n해석은 결과_20261223_LK23b7.txt 아래에 사람이 씀.\n");
}
