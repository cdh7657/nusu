// 누수감지기 v2 핵심 로직 (아두이노와 무관한 순수 C++ — leak/sim2 에서 모의 시험)
//
// 구성: [메인밸브]→[스트레이너]→[래칭 솔레노이드 밸브]→[초음파 유량계]→[압력센서]→ 집 안 분기
//
// 1) SigDetector : 압력 1,000회/초를 받아 "수전 열림/닫힘 파형"과 "급격한 계단형 하강(파손 의심)"을 찾는다
// 2) Core        : 1초마다 유량·압력·파형 이벤트를 받아
//                  - 밸브가 열려 있을 때: 장시간 흐름·설명 안 되는 흐름·큰 흐름·집 비움 중 사용 판정
//                  - 1시간 안 쓰면 밸브를 잠그고 3분 압력시험 → 유지되면 "새지 않음 확인" 상태로 대기
//                  - 잠긴 동안 열림 파형이 오면 즉시 열고, 파형 없이 압력이 빠지면 누수로 보고 잠근 채 알림
// 3) 온도 보정(LK-2.1): 잠긴 배관은 물 온도만 변해도 압력이 오르내린다. 냉수·온수 배관 온도(DS18B20)로
//    "온도 때문에 변한 압력"을 빼고 판정한다. 계수는 그 집에서 잠긴 동안 "데워지는" 구간에서만 배운다
//    (누수는 압력을 내리기만 하므로, 오르는 구간에서 배우면 누수가 계수에 섞여 들어가지 않는다)
// 4) 동파 위험 신호(보조 기능, 알림만): 배관 저온, 틀어 둔 물이 멈춤, 잠긴 동안 온도로 설명 안 되는 압력 상승
//    → 날씨와 합쳐서 최종 문구는 서버가 정한다. 계량기함·땅속 구간은 못 본다
// 5) 밸브 원칙(2026-11-29 정정, 2026-12-16 다시 정정): 열린 상태의 이상 신호는 알림만. 고객이 잠그기를 누르거나 자동 잠금을 켰을 때만 잠근다.
//    잠그고 시험하다 누수로 판정되면 다시 열고 알린다(12/16: 누수 대응의 모든 선택은 고객). 고객이 앱에서 잠그기를 누르면
//    그때 잠금 유지(ST_LEAK_HELD). 11/29의 "시험 중 누수면 잠금 유지"는 서버 cfg autoProtect=1로만 켬
// 모든 기준값은 Cfg 로 바꿀 수 있고, 서버 /leak/{코드}/cfg 로 내려받는다. 기준값은 시험 전 초기값이다.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

// ---------------- 파형 이벤트 ----------------
enum SigType { SIG_NONE = 0, SIG_OPEN = 1, SIG_CLOSE = 2, SIG_STEP = 3 };
struct Sig { uint8_t type; uint32_t tMs; float mag; uint16_t durMs; };

struct SigDetector {
  // 기준값
  float openThr = 0.04f;    // 50ms 동안 이만큼 떨어지면 열림 후보 (bar)
  float closeThr = 0.04f;   // 50ms 동안 이만큼 오르면 닫힘 후보
  uint16_t stepMs = 15;     // 이 시간 안에 대부분 떨어지면 "계단형"(파손 의심)
  float stepMag = 0.30f;    //   그리고 이만큼 이상 떨어질 때
  // 상태
  static const int N = 64;  // 64ms 기록 (1kHz)
  float buf[N]; int bi = 0, bn = 0;
  int mode = 0;             // 0 대기, -1 하강 추적, +1 상승 추적
  uint32_t evStart = 0, quietSince = 0;
  float evRef = 0, evExt = 0;
  static const int TR = 1500; float tr[TR]; int trn = 0;  // 하강 중 압력 기록(최대 1.5초)
  Sig out[8]; int nout = 0;  // Core가 1초마다 가져감

  float ago(int k) const { return buf[(bi - 1 - k + N * 2) % N]; }
  void emit(uint8_t ty, uint32_t t, float mag, uint16_t d) { if (nout < 8) out[nout++] = {ty, t, mag, d}; }

  // 센서 잡음을 줄이려고 8ms 이동평균을 먼저 낸다(수전 파형은 수십~수백 ms라 모양은 그대로)
  static const int MA = 8; float ma[MA]; int mi = 0, mn = 0; float msum = 0;
  void feed(uint32_t tMs, float raw) {
    if (mn == MA) msum -= ma[mi]; else mn++;
    ma[mi] = raw; msum += raw; mi = (mi + 1) % MA;
    float p = msum / mn;
    buf[bi] = p; bi = (bi + 1) % N; if (bn < N) bn++;
    if (bn < 51) return;
    float d50 = p - ago(50);
    if (mode == 0) {
      if (d50 < -openThr) {
        mode = -1; evStart = tMs - 50; evRef = ago(50); evExt = p; quietSince = 0; trn = 0;
        for (int k = 50; k >= 1; k--) tr[trn++] = ago(k);   // 시작 전 50ms 포함
        tr[trn++] = p;
      }
      else if (d50 > closeThr) { mode = +1; evStart = tMs - 50; evRef = ago(50); evExt = p; quietSince = 0; }
      return;
    }
    if (mode == -1) {
      if (p < evExt) evExt = p;
      if (trn < TR) tr[trn++] = p;
      // 하강이 멈췄는지(50ms 변화가 작음) 100ms 동안 확인. 1.5초 넘게 이어지면 그 자리에서 끝냄
      if (fabsf(d50) < openThr / 3) { if (!quietSince) quietSince = tMs; } else quietSince = 0;
      if ((quietSince && tMs - quietSince >= 100) || trn >= TR) {
        float mag = evRef - evExt;
        // 10%→90% 하강에 걸린 시간 = 하강 속도의 모양 (사람이 연 수전은 느리고, 파손은 급함)
        float a = evRef - 0.1f * mag, b = evRef - 0.9f * mag; int i10 = -1, i90 = -1;
        for (int i = 0; i < trn; i++) { if (i10 < 0 && tr[i] <= a) i10 = i; if (i90 < 0 && tr[i] <= b) { i90 = i; break; } }
        uint16_t dur = (i10 >= 0 && i90 >= i10) ? (uint16_t)(i90 - i10) : (uint16_t)trn;
        bool step = dur <= stepMs && mag >= stepMag;
        emit(step ? SIG_STEP : SIG_OPEN, evStart, mag, dur);
        mode = 0;
      }
    } else {
      if (p > evExt) evExt = p;
      if (fabsf(d50) < closeThr / 3) { if (!quietSince) quietSince = tMs; } else quietSince = 0;
      if (quietSince && tMs - quietSince >= 100) { emit(SIG_CLOSE, evStart, evExt - evRef, (uint16_t)(tMs - evStart)); mode = 0; }
    }
  }
};

// ---------------- 판정 ----------------
enum State { ST_OPEN = 0, ST_HOLD = 1, ST_CLOSED_OK = 2, ST_LEAK_HELD = 3, ST_OVERRIDE = 4 };
enum Alert {
  AL_NONE = 0, AL_BURST, AL_UNEXPLAINED, AL_RESIDUAL, AL_CONTINUOUS, AL_AWAY_USE,
  AL_HOLD_LEAK, AL_CLOSED_DROP, AL_VALVE_FAULT, AL_NIGHT_FLOW, AL_SENSOR, AL_PROTECT,
  AL_COLD, AL_TRICKLE_STOP, AL_PRESS_RISE, AL_TEMP_UNSURE, AL_COUNT
};
static const char* ALERT_NAME[AL_COUNT] = {"", "burst", "unexplained", "residual", "continuous", "away_use",
                                           "hold_leak", "closed_drop", "valve_fault", "night_flow", "sensor", "protect",
                                           "cold", "trickle_stop", "press_rise", "temp_unsure"};
enum Action { ACT_NONE = 0, ACT_OPEN = 1, ACT_CLOSE = 2 };

struct Cfg {
  float qMin = 0.3f;          // 이 유량(L/분) 넘으면 "흐름 있음"
  float burstLpm = 15.0f;     // 큰 흐름
  uint32_t burstSec = 180;
  uint32_t unexplSec = 300;   // 열림 파형 없이 시작된 흐름이 이만큼 이어지면
  uint32_t residualSec = 180; // 닫힘 파형 뒤 남은 작은 흐름이 이만큼 이어지면
  float residualMax = 3.0f;
  uint32_t contDay = 1200, contNight = 900; // 장시간 흐름(초)
  float awayL = 10.0f;        // 집 비움 중 누적
  uint32_t idleCloseSec = 3600, idleCloseAwaySec = 60; // (idleCloseSec는 J②부터 안 씀) 집 비움 잠금까지 조용한 시간
  // J② (12/1): 밸브는 평소 열림. 잠금은 ① 압력시험 3분 ② 집 비움 ③ 누수 잠금 세 가지뿐
  uint32_t testEverySec = 3600; // 마지막 시험 뒤 이만큼 지나야 다음 시험
  uint32_t testQuietSec = 600;  // 유량 0이 이만큼 이어져야 시험 시작(물 쓰는 중이면 미룸)
  float qZero = 0.05f;          // 이 밑이면 "유량 0"(L/분). 유량계 시동유량 2L/h ≈ 0.033
  uint32_t noTestSec = 3600;    // 시험할 때가 됐는데 유량이 한 번도 0이 안 된 채 이만큼 이어지면 "지속 흐름" 알림
  float fastDrop = 0.5f;        // 시험 중 2초 안에 이만큼 빠지면 수전 사용 → 시험 취소, 바로 열기
  uint32_t holdSec = 180;     // 잠근 직후 압력시험
  float holdDrop = 0.15f;     // 시험 중 이만큼 빠지면 누수
  float useDrop = 0.30f;      // 확인 상태에서 10분 안에 이만큼 빠지면 "파형 없는 하강"
  uint32_t overrideSec = 7200;// 고객이 연 뒤 자동 잠금 안 하는 시간
  float mnfLpm = 0.05f;       // 새벽 최소유량 기준
  uint8_t nightFrom = 0, nightTo = 6; // 취침 시간대(시)
  bool autoProtect = false;   // 잠그고 시험하다 누수로 판정되면 잠금 유지할지. 기본 끔(12/16): 다시 열고 알림 → 고객이 잠그기를 고름
  bool autoLock = false;      // 열린 상태 이상 신호(큰 흐름·파손·집 비움 중 사용·응답 없음)에 장치가 스스로 잠글지.
                              // 기본은 끔: 알림만 보내고, 고객이 앱에서 "안 써요(잠그기)"를 누르거나 이 설정을 켰을 때만 잠금
  uint32_t reBurstSec = 600, reFlowSec = 1800; // 자동 잠금이 꺼져 있으면, 고객이 답할 때까지 큰 흐름은 10분·그 밖 흐름은 30분마다 다시 알림
  uint32_t burstAckSec = 600;  // 낮에 큰 흐름 확인 질문 뒤 응답 없으면 잠그기까지(초)
  float bigLpm = 12.0f;       // 설명 안 되는 흐름이 이만큼 크면 확인 기다리지 않고 잠금
  uint32_t ackWaitDay = 1800, ackWaitNight = 600; // 확인 질문 뒤 응답 없으면 잠그기까지(초)
  float openThrOpen = 0.012f, openThrClosed = 0.04f; // 파형 기준(밸브 열림/잠김). 잠김 기준은 그 집 배관 탄성으로 설치 때 맞춤
  // 온도 보정
  float kMax = 0.20f;         // 압력-온도 계수 상한(bar/℃). 이보다 크게 배워지면 잘못 배운 것으로 보고 자름
  uint8_t kMinWin = 3;        // 이만큼 배워야 보정을 씀
  float tUnstable = 0.5f;     // 보정을 아직 못 배웠는데 시험 중 온도가 이만큼 변하면 판정 보류(오경보 방지)
  uint8_t unsureMax = 3;      // 판정 보류가 연달아 이만큼 나오면 누수로 알림(계속 빠지는 건 숨기지 않음)
  // 동파 위험 신호
  float coldC = 3.0f; uint32_t coldSec = 600;        // 배관(냉수) 온도가 이 밑으로 10분 → 저온 알림
  float trickleStopFrac = 0.3f; uint32_t trickleStopSec = 300; // 틀어 둔 물이 설정의 30% 밑으로 5분 → 멈춤 알림
  float riseFreeze = 0.30f;   // 잠긴 동안 30분 사이 온도로 설명 안 되는 압력 상승(bar)
  uint32_t openCheckSec = 10; // 수전 파형으로 연 뒤 압력 회복 확인 시점(초). 전동볼밸브 3~5초 + 여유
};

struct Inputs {
  uint32_t t;      // 초 (epoch)
  uint8_t hour;    // 현지 시각(시)
  float q;         // L/분, <0 이면 유량계 오류
  float p;         // bar, 1초 평균. <0 이면 압력센서 오류
  float tc = NAN, th = NAN;  // 냉수·온수 배관 온도(℃). 센서 없으면 NAN
  bool away, trickle; float trickleLpm;
  bool cmdOpen;    // 고객앱 "열기"
  bool cmdTest;    // 고객앱 "지금 점검"
  bool ack;        // 고객앱 "쓰는 중이에요" (흐름이 멈출 때까지 유효)
  bool cmdClose;   // 고객앱 "아니요, 안 써요" → 바로 잠그고 압력시험
};

struct Out { uint8_t act; uint8_t alerts[6]; int na; float info; };

struct Core {
  Cfg c;
  uint8_t st = ST_OPEN;
  bool valveOpen = true;
  // 흐름 추적
  bool flowing = false; uint32_t flowStart = 0, lastFlow = 0, lastSig = 0, lastOpenSig = 0, lastCloseSig = 0;
  bool startHadSig = false; uint32_t burstSince = 0, residSince = 0;
  float awayVol = 0; bool awayPrev = false;
  // 잠금 시험
  uint32_t stSince = 0; float p0 = 0; float pRef10[10]; int r10 = 0; uint32_t lastMin = 0;
  float pSupply = NAN;        // 열린 상태의 평소 정지 압력
  uint32_t openedAt = 0; bool openedBySig = false;
  // 기타
  uint32_t lastFire[AL_COUNT] = {0};
  uint32_t badQ = 0, badP = 0;
  float nightMin = 1e9; int nightDays = 0; uint8_t lastHour = 255;
  uint32_t lastTestPass = 0;
  uint32_t lastTestDone = 0, schedBase = 0, zeroSince = 0, lastZero = 0; // 시험 일정: 마지막 시험 끝, 기준 시각, 유량 0 시작
  bool awayLock = false;        // 이번 잠금이 집 비움 잠금인지
  uint32_t dropSince = 0;       // 시험 중 하강이 처음 기준을 넘은 시각(2초 더 보고 판정)
  float pHist[3] = {0, 0, 0}; uint8_t pHi = 0; // 최근 3초 압력(빠른 하강 판정)
  // 지금 잠긴 이유: 0 열림, 1 시험 잠금, 2 집 비움 잠금, 3 누수 잠금 (정전 처리에 씀)
  uint8_t lockKind() const {
    if (st == ST_LEAK_HELD) return 3;
    if (valveOpen) return 0;
    if (st == ST_CLOSED_OK || (st == ST_HOLD && awayLock)) return 2;
    return 1;
  }
  uint32_t askT = 0; bool acked = false;   // 확인 질문을 보낸 시각, 고객 응답
  // 온도 보정
  float k1 = 0, k2 = 0; int kn = 0;              // 냉수·온수 계수(bar/℃), 배운 구간 수
  double sAA = 0, sAB = 0, sBB = 0, sAP = 0, sBP = 0;
  float tcRef = NAN, thRef = NAN;                // 잠근 순간 온도
  uint32_t winT = 0; float winP = 0, winTc = NAN, winTh = NAN;  // 배우기 구간(10분)
  uint8_t unsure = 0;
  float tc10[10], th10[10];                      // 10분 온도 기록(pRef10과 같은 칸)
  float r30[30], r30c[30], r30h[30]; int i30 = 0, n30 = 0; // 잠긴 동안 30분(1분 간격) 보정 압력·온도
  // 동파 위험
  uint32_t coldSince = 0, trOk = 0, trLow = 0;
  float lastPc = 0;                              // 보정한 압력(상태 보고용)

  bool kReady() const { return kn >= c.kMinWin; }
  static float dT(float a, float b) { return (isnan(a) || isnan(b)) ? 0.0f : a - b; }
  // 잠근 뒤 온도로 생겼을 압력 변화(bar). 보정은 한쪽으로만 쓴다:
  //  - 빠짐 판정(누수): 식어서 빠진 만큼만 되돌려 줌 → 보정 때문에 없는 하강이 생기지 않음
  //  - 오름 판정(결빙): 데워져서 오른 만큼만 빼 줌 → 보정 때문에 없는 상승이 생기지 않음
  //  계수를 잘못 배워도(예: 온수 센서 없이 온수통 영향이 냉수 계수에 섞임) 오경보를 새로 만들지 않게 하려는 것
  float thermal(const Inputs& in) const {
    if (valveOpen || !kReady()) return 0;
    return k1 * dT(in.tc, tcRef) + k2 * dT(in.th, thRef);
  }
  float comp(const Inputs& in) const { float T = thermal(in); return in.p - (T < 0 ? T : 0); }
  float compRise(const Inputs& in) const { float T = thermal(in); return in.p - (T > 0 ? T : 0); }
  // 잠긴 동안 "데워지는" 10분 구간만 배움: ΔP = k1·ΔTc + k2·ΔTh  (최소제곱, 작은 정규화)
  void learn(const Inputs& in, uint32_t t, bool quiet) {
    if (!winT || !quiet) { winT = t; winP = in.p; winTc = in.tc; winTh = in.th; return; }
    if (t - winT < 600) return;
    float a = dT(in.tc, winTc), b = dT(in.th, winTh), dp = in.p - winP;
    winT = t; winP = in.p; winTc = in.tc; winTh = in.th;
    bool warm = (a > 0.2f || b > 0.2f) && a > -0.05f && b > -0.05f;
    if (!warm || dp <= 0) return;
    sAA += a * a; sAB += a * b; sBB += b * b; sAP += a * dp; sBP += b * dp; kn++;
    const double L = 0.05;  // 정규화: 한쪽 온도만 변한 구간이 많아도 계수가 튀지 않게
    double A = sAA + L, B = sAB, D = sBB + L, det = A * D - B * B;
    if (det <= 0) return;
    float x = (float)((D * sAP - B * sBP) / det), y = (float)((A * sBP - B * sAP) / det);
    k1 = fminf(fmaxf(x, 0.0f), c.kMax); k2 = fminf(fmaxf(y, 0.0f), c.kMax);
  }

  bool fire(Out& o, uint8_t a, uint32_t t, uint32_t cool = 6 * 3600) {
    if (lastFire[a] && t - lastFire[a] < cool) return false;
    lastFire[a] = t; if (o.na < 6) o.alerts[o.na++] = a; return true;
  }
  void go(uint8_t s, uint32_t t) { st = s; stSince = t; }
  float curTc = NAN, curTh = NAN;
  void doClose(Out& o, uint32_t t, float p) {
    o.act = ACT_CLOSE; valveOpen = false; p0 = p; tcRef = curTc; thRef = curTh; dropSince = 0;
    for (int i = 0; i < 10; i++) { pRef10[i] = p; tc10[i] = curTc; th10[i] = curTh; }
    n30 = 0; i30 = 0; winT = 0;
  }
  // 전동볼밸브가 다 잠긴 뒤 호출: 잠그는 3~5초 동안의 압력이 아니라 "다 잠긴 압력"을 시험 기준으로 다시 잡음
  void closeDone(float p) {
    if (valveOpen || p <= 0 || st != ST_HOLD) return;
    p0 = p; for (int i = 0; i < 10; i++) pRef10[i] = p;
  }
  void doOpen(Out& o, uint32_t t, bool bySig) { o.act = ACT_OPEN; valveOpen = true; openedAt = t; openedBySig = bySig; }

  // 1초마다 호출. sigs: 지난 1초 동안 SigDetector 가 찾은 파형
  Out step(const Inputs& in, const Sig* sigs, int ns) {
    Out o = {ACT_NONE, {0}, 0, 0};
    uint32_t t = in.t;
    curTc = in.tc; curTh = in.th;
    float pc = comp(in); lastPc = pc;
    float pc2ago = pHist[pHi];                 // 2~3초 전 압력
    pHist[pHi] = pc; pHi = (pHi + 1) % 3;
    if (!schedBase) schedBase = t;
    if (in.q >= 0 && in.q < c.qZero) { if (!zeroSince) zeroSince = t; lastZero = t; } else zeroSince = 0;
    if (!lastZero) lastZero = t;
    bool openSig = false, stepSig = false;
    for (int i = 0; i < ns; i++) {
      if (sigs[i].type == SIG_OPEN) { openSig = true; lastOpenSig = t; lastSig = t; }
      if (sigs[i].type == SIG_CLOSE) { lastCloseSig = t; lastSig = t; }
      if (sigs[i].type == SIG_STEP) { stepSig = true; lastSig = t; }
    }
    // 센서 이상
    if (in.q < 0) { if (!badQ) badQ = t; } else badQ = 0;
    if (in.p < 0) { if (!badP) badP = t; } else badP = 0;
    if ((badQ && t - badQ > 300) || (badP && t - badP > 300)) fire(o, AL_SENSOR, t, 24 * 3600);

    float q = in.q < 0 ? 0 : in.q;
    float qEff = in.trickle ? fmaxf(0, q - in.trickleLpm) : q;
    bool night = c.nightFrom <= c.nightTo ? (in.hour >= c.nightFrom && in.hour < c.nightTo)
                                          : (in.hour >= c.nightFrom || in.hour < c.nightTo);
    // 10분 압력 기록(1분 간격). 잠긴 동안은 온도 보정한 압력으로 기록
    if (!lastMin || t - lastMin >= 60) {
      lastMin = t; pRef10[r10] = pc; tc10[r10] = in.tc; th10[r10] = in.th; r10 = (r10 + 1) % 10;
      if (!valveOpen) { r30[i30] = compRise(in); r30c[i30] = in.tc; r30h[i30] = in.th; i30 = (i30 + 1) % 30; if (n30 < 30) n30++; }
    }
    float pMax10 = pc; for (int i = 0; i < 10; i++) if (pRef10[i] > pMax10) pMax10 = pRef10[i];
    float tSwing10 = 0;  // 10분 안 온도 변화 폭(냉·온수 중 큰 쪽)
    for (int i = 0; i < 10; i++) { tSwing10 = fmaxf(tSwing10, fabsf(dT(in.tc, tc10[i]))); tSwing10 = fmaxf(tSwing10, fabsf(dT(in.th, th10[i]))); }

    // ---- 동파 위험 신호 (알림만, 밸브는 움직이지 않음) ----
    if (!isnan(in.tc) && in.tc < c.coldC) { if (!coldSince) coldSince = t; if (t - coldSince >= c.coldSec) { o.info = in.tc; fire(o, AL_COLD, t, 12 * 3600); } }
    else coldSince = 0;
    if (in.trickle && valveOpen && in.trickleLpm > 0 && in.q >= 0) {
      if (in.q >= in.trickleLpm * 0.5f) { if (!trOk) trOk = t; trLow = 0; }
      else if (in.q < in.trickleLpm * c.trickleStopFrac && trOk && t - trOk >= 60) {
        if (!trLow) trLow = t;
        if (t - trLow >= c.trickleStopSec && fire(o, AL_TRICKLE_STOP, t, 3 * 3600)) { trOk = 0; trLow = 0; }
      }
    } else { trOk = 0; trLow = 0; }
    if (!valveOpen && n30 >= 30) {   // 잠긴 지 30분 이상: 30분 사이 최저점보다 많이 오르고, 냉수 온도는 안 오름
      int old = i30;                 // 가장 오래된 칸
      float mn = r30[0]; for (int i = 1; i < 30; i++) if (r30[i] < mn) mn = r30[i];
      bool warming = dT(in.tc, r30c[old]) > 0.2f || (kReady() ? false : dT(in.th, r30h[old]) > 0.5f);
      float pr = compRise(in);
      if (pr - mn >= c.riseFreeze && !warming) { o.info = pr - mn; fire(o, AL_PRESS_RISE, t, 6 * 3600); }
    }

    // 집 비움 누적
    if (in.away && !awayPrev) awayVol = 0;
    awayPrev = in.away;

    // 고객 "열기"
    if (in.cmdOpen && (st != ST_OPEN && st != ST_OVERRIDE)) { doOpen(o, t, false); go(ST_OVERRIDE, t); return o; }
    if (in.cmdOpen && st == ST_OPEN) { go(ST_OVERRIDE, t); }
    if (in.cmdClose && valveOpen) { doClose(o, t, in.p); awayLock = false; go(ST_LEAK_HELD, t); askT = 0; return o; }  // 고객 "잠그기" = 누수 잠금(고객이 "열기"로 품)

    switch (st) {
      case ST_OPEN:
      case ST_OVERRIDE: {
        if (st == ST_OVERRIDE && t - stSince >= c.overrideSec) go(ST_OPEN, t);
        // 열린 뒤 압력 회복 확인(파형으로 연 경우)
        if (openedBySig && openedAt && t - openedAt == c.openCheckSec && !isnan(pSupply) && in.p < pSupply - 0.5f && qEff < c.qMin)
          fire(o, AL_VALVE_FAULT, t, 3600);
        // 평소 정지 압력 학습
        if (qEff < c.qMin && t - lastSig > 30) pSupply = isnan(pSupply) ? in.p : pSupply + (in.p - pSupply) * 0.01f;
        bool now = qEff >= c.qMin;
        if (now && !flowing) { flowStart = t; startHadSig = (t - lastOpenSig <= 3) || (lastSig && t - lastSig <= 3); residSince = 0; }
        if (now) lastFlow = t;
        flowing = now || (t - lastFlow < 10);  // 10초 이내 끊김은 이어진 것으로
        if (openSig && flowing) startHadSig = true;  // 사용 중 다른 수전 열림
        if (!flowing) { askT = 0; acked = false; }
        if (in.ack) acked = true;
        if (in.away) awayVol += qEff / 60.0f;

        // 큰 흐름
        if (qEff >= c.burstLpm) { if (!burstSince) burstSince = t; } else burstSince = 0;
        // 계단형 파형 = 바로 잠금. 큰 흐름이 이어지면 낮엔 확인 질문 뒤, 밤·집 비움엔 바로 잠금
        uint32_t rB = c.autoLock ? 3600 : c.reBurstSec, rF = c.autoLock ? 3600 : c.reFlowSec;
        if (stepSig && fire(o, AL_BURST, t, rB) && c.autoLock && st != ST_OVERRIDE) { doClose(o, t, in.p); go(ST_LEAK_HELD, t); return o; }
        if (burstSince && t - burstSince >= c.burstSec && !acked) {
          bool f = fire(o, AL_BURST, t, rB);
          if (f && !askT) askT = t;
          bool now2 = night || in.away || (askT && t - askT >= c.burstAckSec);
          if (now2 && c.autoLock && st != ST_OVERRIDE) { fire(o, AL_PROTECT, t, 600); doClose(o, t, in.p); go(ST_LEAK_HELD, t); askT = 0; return o; }
        }
        // 집 비움 중 사용
        if (in.away && awayVol >= c.awayL) {
          if (fire(o, AL_AWAY_USE, t)) { if (c.autoLock && st != ST_OVERRIDE) { doClose(o, t, in.p); go(ST_LEAK_HELD, t); return o; } }
        }
        if (flowing) {
          uint32_t dur = t - flowStart;
          // 열림 파형 없이 시작된 흐름
          if (!startHadSig && dur >= c.unexplSec) {
            bool f = fire(o, AL_UNEXPLAINED, t, rF);
            if (f && !askT) askT = t;
            if (f && (in.away || qEff >= c.bigLpm) && c.autoLock && st != ST_OVERRIDE) { doClose(o, t, in.p); go(ST_LEAK_HELD, t); return o; }
          }
          // 닫힘 파형 뒤 남은 작은 흐름
          if (lastCloseSig > lastOpenSig && lastCloseSig >= flowStart && qEff < c.residualMax) {
            if (!residSince) residSince = lastCloseSig;
            if (t - residSince >= c.residualSec && fire(o, AL_RESIDUAL, t, rF) && !askT) askT = t;
          } else residSince = 0;
          // 장시간 흐름
          if (dur >= (night ? c.contNight : c.contDay) && fire(o, AL_CONTINUOUS, t, rF) && !askT) askT = t;
          // 확인 질문에 응답이 없으면 잠금
          if (askT && !acked && t - askT >= (night ? c.ackWaitNight : c.ackWaitDay) && c.autoLock && st != ST_OVERRIDE) {
            fire(o, AL_PROTECT, t, 600); doClose(o, t, in.p); go(ST_LEAK_HELD, t); askT = 0; return o;
          }
        }
        // 새벽 최소유량 (밸브가 밤새 열려 있을 때)
        if (in.hour != lastHour) {
          if (lastHour == 5 && in.hour == 6) {
            if (nightMin < 1e8 && nightMin >= c.mnfLpm) nightDays++; else nightDays = 0;
            if (nightDays >= 3) fire(o, AL_NIGHT_FLOW, t, 24 * 3600);
            nightMin = 1e9;
          }
          lastHour = in.hour;
        }
        if (in.hour >= 2 && in.hour < 5 && in.q >= 0 && qEff < nightMin) nightMin = qEff;

        // J② 압력시험: 마지막 시험 뒤 1시간 + 유량 0이 10분 → 3분 잠금 시험. 물 쓰는 중이면 미룸
        bool quiet = zeroSince && t - zeroSince >= c.testQuietSec && !flowing;
        uint32_t base = lastTestDone ? lastTestDone : schedBase;
        bool due = t - base >= c.testEverySec;
        bool manual = in.cmdTest && zeroSince && t - zeroSince >= 30 && !flowing;   // 고객 "지금 점검": 30초만 조용하면
        if (st == ST_OPEN && !in.trickle && in.p > 0 && !in.away && ((quiet && due) || manual)) {
          doClose(o, t, in.p); awayLock = false; go(ST_HOLD, t); break;
        }
        // 집 비움 잠금: 집 비움 중 조용하면 잠그고 시험 → 통과하면 잠근 채 유지
        if (st == ST_OPEN && in.away && !in.trickle && in.p > 0 && !flowing && zeroSince && t - zeroSince >= c.idleCloseAwaySec) {
          doClose(o, t, in.p); awayLock = true; go(ST_HOLD, t); break;
        }
        // 계속 흘러서 시험을 못 함 → "지속 흐름" (물 틀어 둠 = 동파 주의 상태면 뺌)
        if (st == ST_OPEN && !in.trickle && due && t - lastZero >= c.noTestSec) {
          o.info = q; fire(o, AL_CONTINUOUS, t, rF);
        }
        break;
      }
      case ST_HOLD: {
        if (openSig || stepSig || pc2ago - pc >= c.fastDrop) {               // 수전 사용(압력 급락) → 시험 취소, 바로 열기
          doOpen(o, t, true); go(ST_OPEN, t); awayLock = false; break;       //   (취소는 시험으로 치지 않음 → 다시 조용해지면 시험)
        }
        // 하강이 기준을 넘어도 2초 더 봄: 수전을 막 연 첫 1초는 "급락"이 아직 덜 보여 누수로 오판할 수 있음
        if (p0 - pc >= c.holdDrop && !dropSince) { dropSince = t; break; }
        if (p0 - pc < c.holdDrop) { dropSince = 0; }
        else if (t - dropSince < 2) break;
        if (p0 - pc >= c.holdDrop) {                                         // 아무도 안 여는데 (온도 보정한) 압력이 빠짐
          dropSince = 0;
          o.info = p0 - pc;
          float sw = fmaxf(fabsf(dT(in.tc, tcRef)), fabsf(dT(in.th, thRef)));
          if (!kReady() && sw > c.tUnstable && unsure + 1 < c.unsureMax) {
            // 온도가 크게 변하는 중이라 누수인지 식어서 빠진 건지 모름 → 열고 나중에 다시 시험
            unsure++; fire(o, AL_TEMP_UNSURE, t, 24 * 3600);
            doOpen(o, t, false); go(ST_OPEN, t); lastSig = t; lastTestDone = t; awayLock = false; break;
          }
          unsure = 0;
          fire(o, AL_HOLD_LEAK, t, 24 * 3600);
          lastTestDone = t; awayLock = false;
          if (c.autoProtect) go(ST_LEAK_HELD, t); else { doOpen(o, t, false); go(ST_OPEN, t); }
          break;
        }
        if (t - stSince >= c.holdSec) {                                      // 통과
          lastTestPass = t; lastTestDone = t; unsure = 0;
          if (awayLock && in.away) go(ST_CLOSED_OK, t);                      // 집 비움: 잠근 채 유지
          else { awayLock = false; doOpen(o, t, false); go(ST_OPEN, t); }    // 평소: 바로 다시 엶
        }
        break;
      }
      case ST_CLOSED_OK: {   // J②부터는 집 비움 잠금 상태
        if (!in.away) { doOpen(o, t, false); go(ST_OPEN, t); awayLock = false; break; }   // 집 비움 해제 → 열기
        if (openSig || stepSig) { doOpen(o, t, true); go(ST_OPEN, t); awayLock = false; break; }   // 사용 → 즉시 열기
        learn(in, t, t - lastSig > 600);                                         // 조용한 10분 구간으로 온도 계수 배우기
        if (pMax10 - pc >= c.useDrop) {                                         // 파형 없이 빠짐
          o.info = pMax10 - pc;
          bool thermal = !kReady() && tSwing10 > c.tUnstable;                    // 못 배웠는데 온도가 크게 변함
          if (in.away && thermal) { fire(o, AL_TEMP_UNSURE, t, 24 * 3600); }
          else if (in.away) { fire(o, AL_CLOSED_DROP, t, 3600); if (c.autoProtect) { go(ST_LEAK_HELD, t); break; } }
          doOpen(o, t, true); go(ST_OPEN, t);   // 평소: 천천히 연 수전일 수 있으니 열고, 열린 뒤 판정(설명 안 되는 흐름)으로 확인
          startHadSig = false; flowStart = t; flowing = true; lastFlow = t;
        }
        break;
      }
      case ST_LEAK_HELD: {
        // 잠근 채 유지. 하루 1번 다시 알림
        if (t - stSince >= 24 * 3600) { stSince = t; lastFire[AL_HOLD_LEAK] = 0; fire(o, AL_HOLD_LEAK, t); }
        break;
      }
    }
    return o;
  }
};
