// LK-2.3b 벤치판 모의 시험: 펌웨어(nusu_leak2.ino) 1초 루프를 그대로 흉내 내고,
// 분리형 구동기 AT12-3T(릴레이 NC 배선)·유량센서 YF-B1·1초 기록을 모형으로 붙여 core.h·bench.h 를 돌린다.
// 모형 값(공급압·배관 탄성·구동기 4초·YF-B1 시동 유량·펄스 수)은 가정이다. 실물 벤치 결과가 아니다.
//   빌드: g++ -O2 -o bench_sim leak/sim3/bench_sim.cpp && ./bench_sim
#include "../firmware/nusu_leak2/core.h"
#include "../firmware/nusu_leak2/bench.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <cstdlib>

struct Use { double tStart, dur, q, rampMs; double hot = 0; };   // hot: 이 사용 중 온수(보일러를 지나는) 몫

// ---- 모형 가정 ----
static const double PS = 3.5, KLOSS = 0.003, CAP = 0.10;   // 공급압(bar), 열린 상태 손실, 닫힌 배관 탄성(L/bar) — sim2와 같음
static const double TRAVEL_MS = 4000;                       // AT12-3T 90° 약 4초(사양서)
static const double YF_START = 0.8;                         // YF-B1이 돌기 시작하는 유량(L/분, 가정 — 사양 하한 1L/분)
static const double YF_PPL = 660;                           // 실제 펄스/L(가정 = 판매처 값)

struct Cfg3 {
  uint8_t vType = 1;        // 펌웨어 밸브 종류
  bool sensor = true;       // YF-B1 꽂음
  double leakQ = 0, leakAt = -1;
  double closeCmdAt = -1;   // 고객 "잠그기" 누르는 시각(초)
  bool autoProtect = false;
  bool away = false;          // 집 비움 켬(처음부터)
  double trickleSet = 0, trickleQ = 0;   // 물 틀어둠: 고객 설정값, 실제 흐름(L/분)
  double tc0 = NAN, tcRate = 0, tcMin = -5;   // 배관 온도(℃): 처음 값, 시간당 변화
  uint8_t flowPos = 0;        // 0 유량센서 밸브 뒤, 1 밸브·보일러 분기 앞
  std::vector<Use> boiler;    // 보일러 보충수(밸브 앞 분기라 밸브와 상관없이 흐름)
  double heatQ = 0, heatAt = -1;   // 난방배관 누수 → 보충수가 계속
  // ---- 12/17 저녁: flowPos 2 = 보일러 분기가 밸브 뒤, 보일러 급수관에 F2 ----
  bool f2 = true;             // F2 꽂음(flowPos 2일 때)
  double f2Start = 0.8;       // F2가 돌기 시작하는 유량(YF-B1 가정 0.8, 저유량 센서면 더 낮음)
  double boilP = 1.2;         // 잠긴 동안 보일러가 갇힌 물을 이 압력까지만 빨아들임(난방 압력, 추정)
  double hotLeakQ = 0, hotLeakAt = -1;   // 온수 쪽(보일러 뒤) 누수
  uint8_t noAnsLock = 0;      // 무응답 잠금 선택(0 안 고름, 1 10분, 2 30분, 3 안 잠금)
  double ackAt = -1;          // 고객 "쓰는 중이에요" 누르는 시각
  double t20 = NAN, t2Rate = 0, t2MissAt = -1;   // TS2 온도(처음 값, 시간당 변화), 빠지는 시각
  uint8_t tsNeed = 0;
  // ---- 12/17 밤: TS3 보일러 온수 출구 배관 온도 ----
  bool ts3 = false;           // TS3 꽂음
  double fireQ = 2.0;         // 보일러가 온수 불을 켜는 최소 유량(L/분, 추정. 기종마다 다름)
  double thAmb = 15, thSet = 45, thMains = 8;   // 보일러실, 온수 설정, 수돗물 온도(℃)
  double th3MissAt = -1;      // TS3가 빠지는 시각
  double openCmdAt = -1;      // 고객 앱 "열기" 누르는 시각(초)
};

struct Res {
  int alerts[AL_COUNT] = {0}; double first[AL_COUNT];
  int tests = 0;                 // 펌웨어가 잠금 시험을 시작한 횟수
  double physClosedSec = 0;      // 실제 밸브가 다 잠겨 있던 시간 합
  double maxPhysClosedRun = 0;   // 가장 길게 잠겨 있던 한 번(초)
  double lostL = 0, trueL = 0, measL = 0;
  int flowEps = 0, testRecs = 0;
  int mkSeen = 0, hotUse = 0, mkHid = 0;   // F2로 본 보충수·온수 사용 횟수, 시험에서 보충수로 본 횟수
  double lockAt = -1;            // 누수 잠금(LEAK_HELD) 들어간 시각
  int lockN = 0;                 // 누수 잠금에 들어간 횟수(정상 생활 헛잠금 확인)
  double openPressAt = -1, openDoneAt = -1, relockAt = -1;   // 고객 "열기" 누른 시각, 밸브 다 열린 시각, 그 뒤 다시 누수 잠금된 시각
  int secSamples = 0, secBatches = 0, secDuringUse = 0, secMaxBatch = 0;
  uint8_t endSt = 0; bool endPhysOpen = true; bool endTarget = true;
  double reopenAfterTap = -1;    // 시험 중 수전을 연 뒤 실제 밸브가 다 열리기까지(초)
};

static bool p2Report(const Cfg3& K) { return K.flowPos == 2; }
Res run(const char* name, const Cfg3& K, std::vector<Use> uses, double hours, double tapDuringTestAt = -1) {
  Core core; core.c.autoProtect = K.autoProtect; core.c.flowPos = K.flowPos; SigDetector sd; FlowPulse fp; fp.ppl = 660; SecLog sl;
  core.c.noAnsLock = K.noAnsLock; core.c.tsNeed = K.tsNeed; FlowPulse fp2; fp2.ppl = 660; double pulseAcc2 = 0; uint32_t pulses2 = 0;
  uint32_t mkKT = 0, resT = 0; bool acked = false;
  std::mt19937 rng(7); std::normal_distribution<double> nz(0, 0.003);
  Res r; for (int i = 0; i < AL_COUNT; i++) r.first[i] = -1;
  const uint32_t T0 = 1767000000;
  // 펌웨어 밸브 상태 (ino 와 같은 이름)
  bool valveIsOpen = true, vMoving = false; uint32_t vStart = 0, vDoneMs = 0; const uint32_t RUN = 6000, SETTLE = 1500;
  bool vChk = false; uint32_t vChkFrom = 0; int vChkN = 0;
  // 실물
  double pos = 1.0;              // 1 = 다 열림, 0 = 다 잠김
  double p = PS, hammer = 0, prevTap = 0, closedRun = 0;
  double pulseAcc = 0; uint32_t pulses = 0;
  double accP = 0; int accN = 0;
  bool tapOn = false; uint32_t tapOnMs = 0, lastSigMs = 0;
  bool testTapArmed = tapDuringTestAt >= 0; double tapStart = -1;
  bool closePressed = false, openPressed = false; bool feOn = false; double feLast = 0;
  double dhw = 0, th3 = K.thAmb;   // 보일러 온수 쪽으로 지나는 물(L/분), TS3 배관 온도
  for (long ms = 0; ms < (long)(hours * 3600000); ms++) {
    double ts = ms / 1000.0;
    // --- 밸브 출력 → 구동기 ---
    bool in1, in2; valveLevels(K.vType, false, valveIsOpen, vMoving, in1, in2);
    bool white12 = !in1;                       // 릴레이1 NC → 흰색. 릴레이 켜지면 끊김
    double tgt = white12 ? 1.0 : 0.0;
    if (pos < tgt) pos = std::min(tgt, pos + 1.0 / TRAVEL_MS); else if (pos > tgt) pos = std::max(tgt, pos - 1.0 / TRAVEL_MS);
    bool physClosed = pos <= 0.0;
    // --- 수전·누수 ---
    double tap = 0, hotTap = 0;
    for (auto& u : uses) if (ts >= u.tStart && ts < u.tStart + u.dur) {
      double e = (ts - u.tStart) * 1000.0, f = e < u.rampMs ? e / u.rampMs : 1.0;
      double eEnd = (u.tStart + u.dur - ts) * 1000.0; if (eEnd < 80) f *= eEnd / 80.0;
      tap += u.q * f; hotTap += u.q * f * u.hot;
    }
    if (tapStart >= 0 && ts >= tapStart && ts < tapStart + 60) tap += 6.0 * std::min(1.0, (ts - tapStart) / 0.3);
    double leak = (K.leakAt >= 0 && ts >= K.leakAt) ? K.leakQ : 0;
    tap += K.trickleQ;
    double boil = (K.heatAt >= 0 && ts >= K.heatAt) ? K.heatQ : 0;
    for (auto& u : K.boiler) if (ts >= u.tStart && ts < u.tStart + u.dur) boil += u.q;
    double hleak = (K.hotLeakAt >= 0 && ts >= K.hotLeakAt) ? K.hotLeakQ : 0;
    bool p2 = K.flowPos == 2;   // 보일러가 밸브 뒤: 밸브가 보충수·온수도 같이 끊음
    // --- 배관 ---
    double qThrough, q2 = 0;    // q2: 보일러 급수관(F2)으로 지나는 물
    if (!physClosed) {
      double q = tap + leak + (p2 ? boil + hleak : 0); double target = PS - KLOSS * q * q;   // 도는 중인 밸브는 다 잠길 때까지 물이 통한다고 봄(손실 무시)
      if (prevTap > tap + 1.0) hammer += 0.15; hammer *= 0.995;
      p += (target + hammer * std::sin(ms * 0.3) - p) * 0.2; qThrough = q;
      r.lostL += (leak + (p2 ? hleak : 0)) / 60000.0; r.trueL += (tap + leak) / 60000.0;
      if (p2) q2 = hotTap + boil + hleak;
      dhw = hotTap + (p2 ? hleak : 0);
    } else {
      double frac = p > 0 ? std::sqrt(std::max(0.0, p) / PS) : 0;
      double lk = leak + (p2 ? hleak : 0);
      double qo = (tap + lk) * frac;
      double qb = p2 ? boil * std::sqrt(std::max(0.0, p - K.boilP) / (PS - K.boilP)) : 0;   // 보일러는 난방 압력까지만 빨아들임
      p -= ((qo + qb) / 60000.0) / CAP; if (p < 0) p = 0; qThrough = 0;
      r.lostL += lk * frac / 60000.0; r.trueL += qo / 60000.0;
      if (p2) q2 = (hotTap + hleak) * frac + qb;
      dhw = (hotTap + (p2 ? hleak : 0)) * frac;
    }
    prevTap = tap;
    if (physClosed) { r.physClosedSec += 0.001; closedRun += 0.001; if (closedRun > r.maxPhysClosedRun) r.maxPhysClosedRun = closedRun; } else closedRun = 0;
    // --- YF-B1 펄스 (센서는 밸브 뒤, 압력 티 앞) ---
    double qSeen = qThrough + (K.flowPos == 1 ? boil : 0);   // 위치 1이면 보충수도 센서를 지남
    if (K.sensor && qSeen >= YF_START) { pulseAcc += qSeen * YF_PPL / 60000.0; while (pulseAcc >= 1) { pulses++; pulseAcc -= 1; } }
    if (p2 && K.f2 && q2 >= K.f2Start) { pulseAcc2 += q2 * YF_PPL / 60000.0; while (pulseAcc2 >= 1) { pulses2++; pulseAcc2 -= 1; } }
    // --- 압력 4개 평균 1kHz 흉내 → 파형 ---
    double pm = p + nz(rng);
    sd.openThr = sd.closeThr = valveIsOpen ? core.c.openThrOpen : core.c.openThrClosed;
    sd.feed((uint32_t)ms, (float)pm); accP += pm; accN++;
    // --- 밸브 구동 시간 (valveTick) ---
    if (vMoving && (uint32_t)ms - vStart >= RUN) {
      vMoving = false; vDoneMs = ms;
      if (!valveIsOpen) { core.closeDone((float)pm); vChk = true; vChkFrom = ms + SETTLE; vChkN = 0; }
      if (valveIsOpen && tapStart >= 0 && r.reopenAfterTap < 0) r.reopenAfterTap = -2;   // 표시만
    }
    if (tapStart >= 0 && r.reopenAfterTap < 0 && pos >= 1.0 && ts > tapStart + 0.5) r.reopenAfterTap = ts - tapStart;
    if (ms % 1000 != 999) continue;
    // ======== 펌웨어 1초 루프 ========
    uint32_t t = T0 + (uint32_t)ts;
    float qp = fp.update(pulses); pulses = 0;
    float qNow = fp.seen ? qp : 0; float pNow = (float)(accP / accN); accP = 0; accN = 0;
    float qp2 = fp2.update(pulses2); pulses2 = 0;
    bool settling = vMoving || (vDoneMs && (uint32_t)ms - vDoneMs < SETTLE);
    int ns = settling ? 0 : sd.nout;
    if (!fp.seen) {   // 압력 파형으로 물 사용 판단
      for (int i = 0; i < ns; i++) { lastSigMs = ms; if (sd.out[i].type == SIG_OPEN) { tapOn = true; tapOnMs = ms; } if (sd.out[i].type == SIG_CLOSE) tapOn = false; }
      if (tapOn && ms - tapOnMs > 30L * 60 * 1000) tapOn = false;
      qNow = (tapOn || (lastSigMs && ms - lastSigMs < 60000)) ? 1.0f : 0.0f;
    }
    Inputs in; in.t = t; in.hour = (uint8_t)(((long)ts / 3600) % 24); in.q = qNow; in.p = pNow;
    in.away = K.away; in.trickle = K.trickleSet > 0; in.trickleLpm = (float)K.trickleSet;
    if (!std::isnan(K.tc0)) in.tc = (float)std::max(K.tcMin, K.tc0 + K.tcRate * ts / 3600.0); in.cmdOpen = false; in.cmdTest = false; in.ack = false;
    in.cmdClose = false;
    if (p2 && K.f2) in.q2 = fp2.seen ? qp2 : 0;
    // TS3: 온수 불 켜짐(점화 유량 이상) → 설정 온도로, 불 안 켜진 흐름 → 수돗물 온도로, 흐름 없음 → 보일러실 온도로 천천히
    { double tgt = dhw >= K.fireQ ? K.thSet : (dhw > 0.05 ? K.thMains : K.thAmb), tau = dhw >= K.fireQ ? 40 : (dhw > 0.05 ? 90 : 900);
      th3 += (tgt - th3) / tau; }
    if (K.ts3 && !(K.th3MissAt >= 0 && ts >= K.th3MissAt)) in.th = (float)(th3 + nz(rng) * 10);
    if (!std::isnan(K.t20) && !(K.t2MissAt >= 0 && ts >= K.t2MissAt)) in.t2 = (float)std::max(K.tcMin, K.t20 + K.t2Rate * ts / 3600.0);
    if (K.ackAt >= 0 && ts >= K.ackAt && !acked && core.askT) { in.ack = true; acked = true; }
    if (K.closeCmdAt >= 0 && ts >= K.closeCmdAt && !closePressed) { in.cmdClose = true; closePressed = true; }
    if (K.openCmdAt >= 0 && ts >= K.openCmdAt && !openPressed) { in.cmdOpen = true; openPressed = true; r.openPressAt = ts; }
    if (r.openPressAt >= 0 && r.openDoneAt < 0 && pos >= 1.0) r.openDoneAt = ts;
    if (r.openPressAt >= 0 && r.relockAt < 0 && core.st == ST_LEAK_HELD && ts > r.openPressAt + 5) r.relockAt = ts;
    uint8_t st0 = core.st;
    core.c.flowReal = fp.seen;
    Out o = core.step(in, sd.out, ns); sd.nout = 0;
    if (core.st == ST_HOLD && st0 != ST_HOLD) {
      r.tests++;
      if (testTapArmed) { tapStart = ts + 30; testTapArmed = false; }   // 시험 시작 30초 뒤 수전을 엶
    }
    if (getenv("DBG") && (o.act || o.na || core.st != st0)) printf("  [%.0fs] st %d→%d act %d na %d q %.2f p %.3f pos %.2f\n", ts, st0, core.st, o.act, o.na, qNow, pNow, pos);
    if (o.act == ACT_CLOSE && valveIsOpen) { valveIsOpen = false; vMoving = true; vStart = ms; }
    if (o.act == ACT_OPEN && !valveIsOpen) { valveIsOpen = true; vMoving = true; vStart = ms; vChk = false; }
    core.valveOpen = valveIsOpen;
    // 잠근 뒤 흐름이 5초 이어지면 덜 잠긴 것 (valveCheckClosed)
    if (K.flowPos == 1) vChk = false;
    if (vChk && !vMoving && !valveIsOpen && (int32_t)(ms - vChkFrom) >= 0) {
      if (qNow >= core.c.qMin) { if (++vChkN >= 5) { vChk = false; r.alerts[AL_VALVE_FAULT]++; valveIsOpen = true; vMoving = true; vStart = ms; core.valveOpen = true; core.st = ST_OPEN; core.stSince = t; } }
      else if ((long)ms - (long)vChkFrom > 30000) vChk = false; else vChkN = 0;
    }
    for (int i = 0; i < o.na; i++) { r.alerts[o.alerts[i]]++; if (r.first[o.alerts[i]] < 0) r.first[o.alerts[i]] = ts; }
    if (core.mkKindT != mkKT) { mkKT = core.mkKindT; if (core.mkKind == 1) r.mkSeen++; else r.hotUse++; }
    r.mkHid = core.mkHidTotal; (void)resT;
    if (core.st == ST_LEAK_HELD && st0 != ST_LEAK_HELD) { if (r.lockAt < 0) r.lockAt = ts; r.lockN++; }
    // 1초 기록 (ino 와 같은 순서)
    bool idle = qNow < core.c.qZero;
    bool logNow = idle || !valveIsOpen || vMoving || (vDoneMs && (uint32_t)ms - vDoneMs < 60000);
    if (sl.needFlush(t, logNow, valveIsOpen)) { r.secBatches++; if (sl.n > r.secMaxBatch) r.secMaxBatch = sl.n; sl.clear(); }
    if (logNow) {
      bool using_ = false; for (auto& u : uses) if (ts >= u.tStart && ts < u.tStart + u.dur) using_ = true;
      if (using_) r.secDuringUse++;
      int n0 = sl.n; sl.add(t, pNow, qNow, valveIsOpen, core.st); r.secSamples += sl.n - n0;
      if (sl.full()) { r.secBatches++; if (sl.n > r.secMaxBatch) r.secMaxBatch = sl.n; sl.clear(); }
    }
    sl.ring(t, pNow, qNow);
    if (qNow >= core.c.qMin && fp.seen) { if (!feOn) { feOn = true; r.flowEps++; } feLast = ts; } else if (feOn && ts - feLast >= 10) feOn = false;
    if (st0 == ST_HOLD && core.st != ST_HOLD) r.testRecs++;
  }
  r.measL = fp.liters(); r.endSt = core.st; r.endPhysOpen = pos >= 1.0; r.endTarget = valveIsOpen;
  static const char* SN[] = {"열림", "시험", "집비움잠금", "누수잠금", "고객엶"};
  double ev = K.leakAt >= 0 ? K.leakAt : (K.hotLeakAt >= 0 ? K.hotLeakAt : (K.heatAt >= 0 ? K.heatAt : -1));
  printf("%-46s", name);
  bool any = false;
  for (int a = 1; a < AL_COUNT; a++) if (r.alerts[a]) {
    any = true; printf(" %s x%d", ALERT_NAME[a], r.alerts[a]);
    if (ev >= 0 && r.first[a] >= ev) printf("(누수 후 %.0f분)", (r.first[a] - ev) / 60.0);
  }
  if (!any) printf(" 알림 없음");
  printf(" | 시험 %d회 · 실제로 잠겨 있던 최장 %.0f초 · 끝 상태 %s/밸브 %s", r.tests, r.maxPhysClosedRun, SN[r.endSt], r.endPhysOpen ? "열림" : "잠김");
  if (K.leakAt >= 0 || K.hotLeakAt >= 0) printf(" · 샌 물 %.1fL", r.lostL);
  if (r.lockAt >= 0 && ev >= 0) printf(" · 누수 잠금 %.0f분째", (r.lockAt - ev) / 60.0);
  if (r.lockN && ev < 0) printf(" · 누수 잠금 %d번(헛잠금)", r.lockN);
  if (r.openPressAt >= 0) { printf(" · 고객 열기 뒤 밸브 다 열림 %.0f초", r.openDoneAt >= 0 ? r.openDoneAt - r.openPressAt : -1.0);
    if (r.relockAt >= 0) printf(", %.0f분 뒤 다시 누수 잠금", (r.relockAt - r.openPressAt) / 60.0); }
  if (p2Report(K)) printf(" · F2 보충수 %d번·온수 %d번 · 시험에서 보충수로 본 것 %d번", r.mkSeen, r.hotUse, r.mkHid);
  printf("\n");
  return r;
}

std::vector<Use> day(int days);
// 온수를 섞어 쓰는 생활(flowPos 2용): 샤워·설거지·목욕 등 5분 넘는 사용은 절반이 온수
std::vector<Use> dayH(int days) { auto v = day(days); for (auto& u : v) if (u.dur >= 300) u.hot = 0.5; return v; }
// 정상 보충수: 하루 한 번, 시각은 날마다 다름(분당 q, dur초)
std::vector<Use> mkDaily(int days, double q, double dur, unsigned seed = 11) {
  std::mt19937 g(seed); std::uniform_real_distribution<double> h(0, 24);
  std::vector<Use> v; for (int d = 0; d < days; d++) v.push_back({d * 86400.0 + h(g) * 3600, dur, q, 500}); return v;
}
std::vector<Use> day(int days) {   // sim2 와 같은 생활 모형
  std::vector<Use> v;
  for (int d = 0; d < days; d++) {
    double o = d * 86400.0;
    v.push_back({o + 7 * 3600, 480, 9, 400});
    for (int i = 0; i < 8; i++) v.push_back({o + 7.2 * 3600 + i * 5400, 45, 6, 250});
    for (int i = 0; i < 15; i++) v.push_back({o + 7.5 * 3600 + i * 3000, 25, 4, 300});
    v.push_back({o + 12 * 3600, 600, 6, 200}); v.push_back({o + 12.4 * 3600, 300, 6, 200});
    v.push_back({o + 19 * 3600, 900, 7, 500}); v.push_back({o + 21.5 * 3600, 600, 9, 400});
    v.push_back({o + 23 * 3600, 30, 4, 300});
  }
  return v;
}

static int ONLY = 0;
static bool S(int n) { return !ONLY || ONLY == n || (ONLY < 0 && n <= -ONLY); }   // 음수면 그 장까지
int main(int argc, char** argv) {
  if (argc > 1) ONLY = atoi(argv[1]);   // 장 번호 하나만 돌리기(예: ./bench_sim 10)
  Cfg3 k; Res rt, a, b; auto d1 = day(1);
  printf("== 1) 밸브 출력: 잠금 명령 뒤 릴레이1(IN1)과 실제 밸브 (AT12-3T, 흰색 ← 릴레이 NC1) ==\n");
  for (int ty = 0; ty <= 1; ty++) {
    printf("vType %d %s: ", ty, ty ? "(새 판, 분리형)    " : "(옛 판, 3선식 구동)");
    double pos = 1; for (int s = 0; s <= 200; s++) {   // 0.1초 단위 20초
      bool i1, i2; valveLevels(ty, false, false, s * 100 < 6000, i1, i2);
      double tgt = i1 ? 0 : 1; for (int k = 0; k < 100; k++) { if (pos < tgt) pos = std::min(tgt, pos + 1 / TRAVEL_MS); else if (pos > tgt) pos = std::max(tgt, pos - 1 / TRAVEL_MS); }
      if (s % 20 == 0) printf("%2ds %s%s ", s / 10, i1 ? "켜짐" : "꺼짐", pos <= 0 ? "/잠김" : pos >= 1 ? "/열림" : "/도는중");
    }
    printf("\n");
  }

  if (S(2)) {
  printf("\n== 2) 잠금 시험 (물 안 씀, 3시간). 모형: 공급압 3.5bar, 닫힌 배관 탄성 0.1L/bar, 구동기 4초 ==\n");
  k = Cfg3(); k.sensor = false;
  k.vType = 0; run("옛 판 동작 · 누수 없음", k, {}, 3);
  k.vType = 1; run("새 판 · 누수 없음", k, {}, 3);
  k.leakQ = 0.3; k.leakAt = 30 * 60;
  k.vType = 0; run("옛 판 동작 · 누수 분당 0.3L", k, {}, 3);
  k.vType = 1; run("새 판 · 누수 분당 0.3L", k, {}, 3);
  k.closeCmdAt = 2 * 3600; run("새 판 · 누수 0.3L · 2시간째 고객이 잠그기", k, {}, 3);
  k.closeCmdAt = -1; k.autoProtect = true; run("새 판 · 누수 0.3L · 서버 autoProtect=1(옛 원칙)", k, {}, 3);
  k = Cfg3(); k.sensor = false;
  rt = run("새 판 · 시험 30초째 수전 엶(분당 6L)", k, {}, 2, 1);
  printf("   → 수전을 연 뒤 실제 밸브가 다 열리기까지 %.1f초 (펌웨어 판단 + 구동기 4초)\n", rt.reopenAfterTap);

  }
  if (S(3)) {
  printf("\n== 3) 유량센서 YF-B1 (펄스 %.0f/L, 분당 %.1fL 밑에서는 안 돈다고 가정) · 생활 1일 ==\n", YF_PPL, YF_START);
  k = Cfg3(); k.sensor = false; a = run("센서 안 꽂음(펄스 0 → 압력 파형 방식)", k, d1, 24);
  k.sensor = true; b = run("센서 꽂음(펄스 방식)", k, d1, 24);
  printf("   → 실제 사용 %.1fL, 펄스로 잰 양 %.1fL (오차 %.1f%%, 모형상 펄스 수가 같으니 계산 확인용)\n", b.trueL, b.measL, (b.measL - b.trueL) / b.trueL * 100);
  k.leakQ = 0.3; k.leakAt = 14 * 3600; run("센서 꽂음 · 14시부터 누수 분당 0.3L", k, d1, 24);
  k.leakQ = 2.0; run("센서 꽂음 · 14시부터 누수 분당 2L", k, d1, 24);
  printf("   펄스 → L/분 계산 (1초): ");
  for (double q : {1.0, 2.0, 6.0, 12.0, 25.0}) { FlowPulse f; f.update(f.armPulses); double pul = q * 660 / 60; printf("%.0fL/분=%.0f펄스→%.2f  ", q, pul, f.update((uint32_t)lrint(pul))); }
  printf("\n   (1초에 펄스 1개 = %.3f L/분. 펄스를 정수로 세므로 분당 1L에서 1초 값은 ±9%% 흔들림)\n", 60.0 / 660);

  }
  if (S(4)) {
  printf("\n== 4) 물 안 쓸 때 1초 기록 (센서 꽂음 · 생활 1일) ==\n");
  printf("   기록한 1초 값 %d개 / 묶음 %d개 (최대 %d초) / 물 쓰는 중에 들어간 값 %d개(잠금 시험 앞뒤로 일부러 남김)\n", b.secSamples, b.secBatches, b.secMaxBatch, b.secDuringUse);
  printf("   센서 안 꽂음: 1초 값 %d개 / 묶음 %d개 / 물 쓰는 중에 들어간 값 %d개 (압력 파형 방식은 사용 뒤 1분까지 '쓰는 중'으로 봄)\n", a.secSamples, a.secBatches, a.secDuringUse);
  printf("   하루 올리는 양(계산): 1초 기록 약 %d회 ≈ %.0fKB + 시험 기록 %d건 + 흐름 기록 %d건(건당 약 100바이트)\n",
         b.secBatches, b.secSamples * 5.5 / 1024, b.testRecs, b.flowEps);

  }
  if (S(5)) {
  printf("\n== 5) 12/17 집 비움 중 누수는 잠금 유지 · 센서 꽂음 ==\n");
  k = Cfg3(); k.away = true; run("집 비움 · 누수 없음 (1일)", k, {}, 24);
  k.leakQ = 1.0; k.leakAt = 4 * 3600; run("집 비움 · 4시부터 누수 분당 1L", k, {}, 24);
  k.leakQ = 0.3; run("집 비움 · 4시부터 누수 분당 0.3L", k, {}, 24);
  k.leakQ = 1.0; k.away = false; run("평소(집에 있음) · 4시부터 누수 분당 1L (비교)", k, {}, 24);

  }
  if (S(6)) {
  printf("\n== 6) 겨울: 잠긴 채 배관이 차가워짐 (집 비움, 10℃에서 시간당 0.5℃씩 내려감) ==\n");
  k = Cfg3(); k.away = true; k.tc0 = 10; k.tcRate = -0.5; run("집 비움 잠금 · 배관 식음 (24시간)", k, {}, 24);
  k.leakQ = 1.0; k.leakAt = 2 * 3600; run("집 비움 · 누수 잠금 뒤 배관 식음", k, {}, 24);

  }
  if (S(7)) {
  printf("\n== 7) 물 틀어둠 (YF-B1이 분당 %.1fL 밑은 못 봄) · 생활 1일 ==\n", YF_START);
  k = Cfg3(); k.trickleSet = 1.0; k.trickleQ = 1.0; run("틀어둠 설정 1.0 · 실제 1.0", k, d1, 24);
  k.trickleSet = 0.6; run("틀어둠 설정 0.6 · 실제 1.0 (설정이 틀림)", k, d1, 24);
  k.leakQ = 0.5; k.leakAt = 14 * 3600; run("틀어둠 1.0 · 14시부터 누수 분당 0.5L 더해짐", k, d1, 24);
  k = Cfg3(); k.trickleSet = 0.5; k.trickleQ = 0.5; run("틀어둠 0.5 (센서가 못 보는 양)", k, d1, 24);

  }
  if (S(8)) {
  printf("\n== 8) 보일러 보충수 · 유량센서 위치별 (보일러 급수는 밸브 앞 분기) ==\n");
  std::vector<Use> mk = {{6.5 * 3600, 60, 1.5, 500}, {18 * 3600, 90, 1.5, 500}};   // 정상 보충: 하루 두 번 1~1.5분
  for (int pos = 0; pos <= 1; pos++) {
    printf("-- 유량센서 위치 %d (%s)\n", pos, pos ? "밸브·보일러 분기 앞" : "밸브 뒤");
    k = Cfg3(); k.flowPos = pos; k.boiler = mk; run("정상 보충만 · 생활 1일", k, d1, 24);
    k.heatQ = 1.0; k.heatAt = 10 * 3600; run("10시부터 난방배관 누수(보충수 분당 1L)", k, d1, 24);
    k.heatQ = 0; k.heatAt = -1; k.boiler = mk;
    for (int i = 0; i < 28; i++) k.boiler.push_back({10 * 3600 + i * 1800.0, 120, 2.0, 500});   // 자동 보충이 30분마다 2분씩
    run("10시부터 난방배관 누수(30분마다 2분 보충)", k, d1, 24);
    k.boiler = mk; k.leakQ = 1.0; k.leakAt = 10 * 3600; run("10시부터 집 쪽 누수 분당 1L", k, d1, 24);
    k = Cfg3(); k.flowPos = pos; k.boiler = mk; k.away = true; k.heatQ = 1.0; k.heatAt = 2 * 3600; run("집 비움 · 2시부터 난방배관 누수 1L", k, {}, 24);
  }

  }
  if (S(9)) {
  printf("\n== 9) 변기·수전 의심(일정 간격 소량 흐름) · 센서 꽂음 ==\n");
  k = Cfg3(); run("정상 생활 3일 (헛알림 확인)", k, day(3), 72);
  { auto u = day(1); for (int i = 0; i < 18; i++) u.push_back({0.5 * 3600 + i * 1200.0, 8, 6, 300});
    run("밤 0시반~6시 20분마다 8초 소량 보충(약 0.8L)", k, u, 24); }
  { auto u = day(1); for (int i = 0; i < 8; i++) u.push_back({1 * 3600 + i * 2400.0 + (i % 2) * 900.0, 8, 6, 300});
    run("소량 보충 간격이 들쭉날쭉(25~55분)", k, u, 24); }

  // ================= 12/17 저녁 결정 =================
  }
  if (S(10)) {
  printf("\n== 10) flowPos 2 (보일러 분기 밸브 뒤 + 보일러 급수관 F2, 급수구 하나) · F2도 YF-B1(분당 0.8L 밑 못 봄) ==\n");
  printf("   모형: 잠긴 동안 보일러는 갇힌 물을 %.1fbar(난방 압력, 추정)까지만 빨아들임. 온수 사용은 5분 넘는 사용의 절반\n", Cfg3().boilP);
  k = Cfg3(); k.flowPos = 2; k.boiler = mkDaily(9, 1.5, 60); run("정상 생활 9일 · 보충수 하루 1번 1분(1.5L/분)", k, dayH(9), 216);
  { auto b = mkDaily(7, 1.5, 60); for (int i = 0; i < 16; i++) b.push_back({7 * 86400.0 + i * 3 * 3600.0 + 1800, 60, 1.5, 500});
    k.boiler = b; k.heatAt = 7 * 86400.0; k.heatQ = 0; run("7일 평소 뒤 8일째부터 보충수 3시간마다(난방배관 누수)", k, dayH(9), 216); }
  k = Cfg3(); k.flowPos = 2; k.boiler = mkDaily(2, 1.5, 60); k.hotLeakQ = 1.5; k.hotLeakAt = 14 * 3600 + 86400;
  run("2일째 14시부터 온수 쪽 누수 분당 1.5L", k, dayH(2), 48);
  k.hotLeakQ = 0.5; run("2일째 14시부터 온수 쪽 누수 분당 0.5L(F2·F1 못 봄)", k, dayH(2), 48);
  k = Cfg3(); k.flowPos = 2; k.boiler = mkDaily(2, 1.5, 60); k.leakQ = 1.0; k.leakAt = 14 * 3600 + 86400;
  run("2일째 14시부터 냉수(집 쪽) 누수 분당 1L (비교)", k, dayH(2), 48);

  }
  if (S(11)) {
  printf("\n== 11) 0.8L/분 밑 보충수(YF-B1 F2가 못 봄) · flowPos 2 ==\n");
  k = Cfg3(); k.flowPos = 2; k.boiler = mkDaily(3, 0.5, 180); run("정상: 하루 1번 3분 분당 0.5L · 3일", k, dayH(3), 72);
  k.boiler = mkDaily(3, 0.5, 180); k.heatQ = 0.5; k.heatAt = 14 * 3600 + 86400; run("2일째 14시부터 보충수가 계속(분당 0.5L)", k, dayH(3), 72);
  k.heatQ = 0.2; run("2일째 14시부터 보충수가 계속(분당 0.2L)", k, dayH(3), 72);
  { k = Cfg3(); k.flowPos = 2; auto b = mkDaily(3, 0.5, 180); for (int i = 0; i < 2 * 48 - 28; i++) b.push_back({86400 + 14 * 3600.0 + i * 1800, 180, 0.5, 500});
    k.boiler = b; k.heatAt = 86400 + 14 * 3600; run("2일째 14시부터 30분마다 3분 보충(분당 0.5L)", k, dayH(3), 72); }
  k = Cfg3(); k.flowPos = 2; k.f2Start = 0.1; k.boiler = mkDaily(3, 0.5, 180); k.heatQ = 0.5; k.heatAt = 14 * 3600 + 86400;
  run("(비교) F2가 저유량 센서(분당 0.1L부터) · 보충수 계속 0.5L", k, dayH(3), 72);
  k = Cfg3(); k.flowPos = 2; k.f2 = false; k.boiler = mkDaily(3, 0.5, 180); k.heatQ = 0.5; k.heatAt = 14 * 3600 + 86400;
  run("(비교) F2 없음 · 보충수 계속 0.5L", k, dayH(3), 72);

  }
  if (S(12)) {
  printf("\n== 12) 집 비움 · flowPos 2 ==\n");
  k = Cfg3(); k.flowPos = 2; k.away = true; k.boiler = mkDaily(2, 1.5, 60); run("집 비움 2일 · 정상 보충수 하루 1번", k, {}, 48);
  k.boiler = mkDaily(2, 0.5, 180); run("집 비움 2일 · 정상 보충수 0.5L/분 3분(F2 못 봄)", k, {}, 48);
  k = Cfg3(); k.flowPos = 2; k.away = true; k.boiler = mkDaily(1, 1.5, 60); k.leakQ = 1.0; k.leakAt = 4 * 3600; run("집 비움 · 4시부터 냉수 누수 1L", k, {}, 24);
  k.leakQ = 0; k.leakAt = -1; k.hotLeakQ = 1.0; k.hotLeakAt = 4 * 3600; run("집 비움 · 4시부터 온수 쪽 누수 1L", k, {}, 24);
  k.hotLeakQ = 0; k.hotLeakAt = -1; k.heatQ = 1.0; k.heatAt = 4 * 3600; run("집 비움 · 4시부터 난방배관 누수(보충수 계속 1L)", k, {}, 24);
  k.heatQ = 0.5; run("집 비움 · 4시부터 난방배관 누수(보충수 계속 0.5L, F2 못 봄)", k, {}, 24);

  }
  if (S(13)) {
  printf("\n== 13) 무응답 큰 누수 잠금(사람 있음, 고객 무응답) · 14시부터 수전 신호 없는 누수 분당 2L · flowPos 2 ==\n");
  const char* NA[] = {"안 고름(알림만)", "10분 뒤 잠금", "30분 뒤 잠금", "잠그지 않음"};
  for (int na = 0; na <= 3; na++) {
    k = Cfg3(); k.flowPos = 2; k.noAnsLock = na; k.leakQ = 2.0; k.leakAt = 14 * 3600;
    char nm[96]; snprintf(nm, sizeof nm, "선택: %s", NA[na]); run(nm, k, dayH(1), 24);
  }
  k = Cfg3(); k.flowPos = 2; k.noAnsLock = 1; k.leakQ = 2.0; k.leakAt = 14 * 3600; k.ackAt = 14 * 3600 + 400;
  run("10분 선택 · 고객이 '쓰는 중' 누름", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.noAnsLock = 1; k.leakQ = 0.6; k.leakAt = 14 * 3600; run("10분 선택 · 누수 분당 0.6L(1L 밑, 무응답 잠금 대상 아님)", k, dayH(1), 24);
  { k = Cfg3(); k.flowPos = 2; k.noAnsLock = 1; auto u = dayH(1); u.push_back({15 * 3600, 2400, 7, 400, 0.6});
    run("10분 선택 · 15시 수전을 열고 40분 샤워(분당 7L)", k, u, 24); }
  { k = Cfg3(); k.flowPos = 2; k.noAnsLock = 1; k.hotLeakQ = 1.5; k.hotLeakAt = 14 * 3600; run("10분 선택 · 온수 쪽 누수 분당 1.5L", k, dayH(1), 24); }

  }
  if (S(14)) {
  printf("\n== 14) TS2(가장 추운 배관) · flowPos 2 ==\n");
  k = Cfg3(); k.flowPos = 2; k.away = true; k.tc0 = 8; k.t20 = 6; k.t2Rate = -0.5; k.tsNeed = 3;
  run("집 비움 잠금 · TS1 8℃ 그대로, TS2 6℃에서 시간당 0.5℃ 내림", k, {}, 24);
  k.away = false; run("평소(열림) · 같은 온도", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.tc0 = 10; k.t20 = 9; k.tsNeed = 3; k.t2MissAt = 2 * 3600; run("TS2가 2시간째 빠짐", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.tc0 = 10; k.tsNeed = 1; run("TS2 없이 설치(TS1만 있어야 함) · 헛알림 확인", k, dayH(1), 24);

  }
  if (S(15)) {
  printf("\n== 15) 변기(F1만) vs 보충수(F2와 F1 같이) · flowPos 2 ==\n");
  { k = Cfg3(); k.flowPos = 2; auto u = dayH(1); for (int i = 0; i < 18; i++) u.push_back({0.5 * 3600 + i * 1200.0, 8, 6, 300});
    run("밤 0시반~6시 20분마다 8초 변기 물 보충(F1만)", k, u, 24); }
  { k = Cfg3(); k.flowPos = 2; for (int i = 0; i < 18; i++) k.boiler.push_back({0.5 * 3600 + i * 1200.0, 20, 1.5, 500});
    run("밤 0시반~6시 20분마다 20초 보일러 보충(F2·F1 같이)", k, dayH(1), 24); }
  }
  if (S(17)) {
  printf("\n== 17) 12/17 21:13 잠금 규칙: 잠금 시험 중 누수면 평소에도 잠근 채 알림, 고객 앱 열기 · flowPos 2 ==\n");
  k = Cfg3(); k.flowPos = 2; k.boiler = mkDaily(9, 1.5, 60); run("정상 생활 9일 · 보충수 하루 1번 (헛잠금 확인)", k, dayH(9), 216);
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.tsNeed = 4; k.boiler = mkDaily(3, 1.5, 60); run("정상 생활 3일 · TS3 꽂음 (헛잠금 확인)", k, dayH(3), 72);
  k = Cfg3(); k.flowPos = 2; k.leakQ = 0.3; k.leakAt = 14 * 3600; run("14시부터 냉수 누수 0.3L/분 (사람 있음)", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.leakQ = 0.02; k.leakAt = 0; run("물방울 누수 0.02L/분 (처음부터)", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.leakQ = 0.3; k.leakAt = 14 * 3600; k.openCmdAt = 15 * 3600; run("0.3L/분 누수 잠금 뒤 15시 고객 앱 열기", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.tc0 = 8; k.tcRate = -0.5; k.tsNeed = 1; k.leakQ = 0.3; k.leakAt = 2 * 3600; run("겨울 새벽 2시 누수 0.3L/분 · 잠긴 채 배관이 식음", k, {}, 24);
  }
  if (S(16)) {
  printf("\n== 16) TS3(보일러 온수 출구 온도) · flowPos 2 · 온수 불 켜는 최소 유량 2L/분 가정 ==\n");
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.tsNeed = 4; k.boiler = mkDaily(3, 1.5, 60);
  run("정상 3일 · 하루 1번 보충수", k, dayH(3), 72);
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.hotLeakQ = 3.0; k.hotLeakAt = 14 * 3600 + 86400;
  run("2일째 14시 온수 쪽 누수 3L/분(불 켜짐)", k, dayH(2), 48);
  k.hotLeakQ = 1.5; run("2일째 14시 온수 쪽 누수 1.5L/분(불 안 켜짐)", k, dayH(2), 48);
  k.hotLeakQ = 0.5; run("2일째 14시 온수 쪽 누수 0.5L/분(F2·F1 못 봄)", k, dayH(2), 48);
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.heatQ = 1.0; k.heatAt = 14 * 3600 + 86400;
  run("2일째 14시 난방배관 누수(보충수 계속 1L/분)", k, dayH(2), 48);
  k.heatQ = 0.5; run("2일째 14시 난방배관 누수(보충수 계속 0.5L/분, F2 못 봄)", k, dayH(2), 48);
  k.heatQ = 0.5; k.f2Start = 0.1; run("(비교) F2 저유량 센서 · 보충수 계속 0.5L/분", k, dayH(2), 48);
  { k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.heatQ = 1.0; k.heatAt = 15 * 3600 + 900; auto u = dayH(1); u.push_back({15 * 3600, 900, 8, 400, 0.6});
    run("15시 15분 샤워 끝나자마자 보충수 계속 1L/분(출구 아직 뜨거움)", k, u, 24); }
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.tsNeed = 4; k.th3MissAt = 2 * 3600; run("TS3가 2시간째 빠짐", k, dayH(1), 24);
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.away = true; k.hotLeakQ = 3.0; k.hotLeakAt = 4 * 3600; k.boiler = mkDaily(1, 1.5, 60);
  run("집 비움 · 4시부터 온수 쪽 누수 3L/분", k, {}, 24);
  k = Cfg3(); k.flowPos = 2; k.ts3 = true; k.away = true; k.heatQ = 1.0; k.heatAt = 4 * 3600;
  run("집 비움 · 4시부터 난방배관 누수(보충수 계속 1L/분)", k, {}, 24);
  }
}
