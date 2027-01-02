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
//    12/17: 단 집 비움 중 누수(시험 누수·잠긴 동안 하강)는 잠금 유지. 사람이 없어 계속 새기 때문(대표 결정)
//    12/17 21:13 다시 정함(대표): 잠금 시험 중 누수면 집 비움 여부와 상관없이 잠근 채 두고 바로 알림, 고객이 앱에서 언제든 엶
//    (autoProtect는 더 안 씀. 판정 보류·보일러 보충으로 본 시험은 전처럼 다시 엶)
// 6) 겨울(12/17): 잠긴 채 배관이 3℃ 밑이면 "잠긴 채 동파 위험" 알림(자동으로 열지 않음, 열기·출동은 고객).
//    물 틀어둠은 켠 뒤 2분 흐름을 배워 그보다 늘어난 흐름만 본다. 보일러 급수는 밸브 앞에서 분기(설치 전제)
// 7) 보일러 보충수(12/17): 보충수는 필요할 때만 잠깐 들어간다. 유량센서가 밸브·보일러 분기 앞(flowPos 1)이면
//    잠긴 동안 보이는 흐름 = 보충수 → 오래 이어지거나 3분 시험 내내 흐르면 난방배관 누수 의심(heat_leak).
//    유량센서가 밸브 뒤(flowPos 0)면 보충수는 안 보여 이 판정은 못 한다
// 8) 12/17 저녁 결정(flowPos 2, 제품 기본): 보일러 급수 분기는 밸브 뒤(기존 배관 그대로), 보일러 급수관에 유량센서 F2.
//    급수구가 하나라 F2 하나로 보충수와 온수를 같이 본다.
//    - F2와 F1이 같이, 수전 신호 없이 짧게(2분 이하) 소량(2L 이하) 흐름 = 보충수 → 하루 횟수·양이 평소의 2배를 넘으면 heat_leak(알림만)
//    - 수전 신호 없이 F2(와 F1)가 5분 넘게 계속 흐름 = 온수 쪽 누수 hot_leak (긴급 알림, 무응답 잠금 대상)
//    - F2가 못 보는 작은 보충수(YF-B1은 0.8L/분 밑을 못 봄): 잠긴 동안 보일러가 갇힌 물을 빨아 압력이 "보일러 압력 근처에서 멈추면" 보충수,
//      계속 빠지거나 0.5bar 밑으로 가면 집 안 누수로 가름(멈추는 압력 1.2bar 안팎은 추정, 벤치에서 확인)
//    - 무응답 큰 누수 잠금: 설치 때 고객이 10분/30분/안 잠금을 고름(noAnsLock). 안 고르면 알림만
//    - TS2(가장 추운 배관): 동파 판정은 TS1·TS2 중 낮은 값. 있어야 할 온도센서가 5분 넘게 안 읽히면 temp_fault(점검)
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
  AL_COLD, AL_TRICKLE_STOP, AL_PRESS_RISE, AL_TEMP_UNSURE, AL_HEAT_LEAK, AL_COLD_LOCKED, AL_FIXTURE, AL_HOT_LEAK, AL_TEMP_FAULT, AL_RELOCK_SOON, AL_HEAT_OFF, AL_COUNT
};
static const char* ALERT_NAME[AL_COUNT] = {"", "burst", "unexplained", "residual", "continuous", "away_use",
                                           "hold_leak", "closed_drop", "valve_fault", "night_flow", "sensor", "protect",
                                           "cold", "trickle_stop", "press_rise", "temp_unsure", "heat_leak", "cold_locked", "fixture_leak",
                                           "hot_leak", "temp_fault", "relock_soon", "heat_off"};   // (b8) relock_soon·heat_off: 알림만, 잠금과 상관없음
// 12/17 누수 의심 위치(1차 규칙). 알림마다 붙여 보내고, 출동 뒤 실제 위치와 짝지어 쌓는다
//   잠금 뒤 압력 하락 = 집 안 급수배관(밸브 뒤, 하락 속도로 크기) · 일정 간격 소량 흐름·잠근 뒤 남는 흐름 = 변기·수전
//   밸브가 잠겼는데 흐름 계속(유량센서가 밸브 앞일 때) = 난방배관(알림만)
//   (flowPos 2) 온수를 안 쓰는데 F2가 계속 흐름 = 온수 배관(보일러 뒤)
enum Loc { LOC_NONE = 0, LOC_HOUSE_PIPE = 1, LOC_FIXTURE = 2, LOC_HEATING = 3, LOC_HOT_PIPE = 4 };
static const char* LOC_NAME[5] = {"", "house_pipe", "fixture", "heating", "hot_pipe"};
static inline uint8_t alertLoc(uint8_t a) {
  if (a == AL_HOLD_LEAK || a == AL_CLOSED_DROP) return LOC_HOUSE_PIPE;
  if (a == AL_FIXTURE || a == AL_RESIDUAL) return LOC_FIXTURE;
  if (a == AL_HEAT_LEAK) return LOC_HEATING;
  if (a == AL_HOT_LEAK) return LOC_HOT_PIPE;
  return LOC_NONE;
}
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
  bool autoProtect = false;   // (12/17 21:13부터 안 씀: 시험 누수면 늘 잠금 유지) 옛 cfg 호환용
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
  uint32_t coldLockedSec = 300; // 밸브가 잠긴 채 배관이 coldC 밑으로 5분 → "잠긴 채 동파 위험" 알림(밸브는 안 엶, 열기·출동은 고객이)
  uint32_t trickleLearnSec = 120; // 물 틀어둠을 켠 뒤 이 시간 흐름 평균을 "틀어 둔 양"으로 배움(설정값과 실제가 다를 수 있어서)
  // 12/17 보일러 보충수(난방배관 누수). 보일러 급수는 밸브 앞에서 분기(설치 전제)
  uint8_t flowPos = 2;        // 유량센서 위치: 0 밸브 뒤(보일러 분기는 밸브 앞, 보충수 안 보임) · 1 밸브·보일러 분기 앞(밸브가 잠겨도 보충수가 보임)
                              //   2 (12/17 확정, 제품 기본) 보일러 분기 밸브 뒤 + 보일러 급수관 F2. 밸브가 집·보일러를 같이 끊음
  uint32_t heatSec = 600;     // (flowPos 1) 밸브가 잠긴 채 흐름이 이만큼 이어지면 난방배관 누수 의심. 정상 보충은 필요할 때 잠깐만
  uint8_t heatTests = 2;      // (flowPos 1) 3분 시험 내내 흐름이 있는 시험이 연달아 이만큼이면 난방배관 누수 의심
  uint8_t heatDayHits = 3;    // (flowPos 1) 밸브가 잠긴 동안 보충수가 들어온 횟수가 24시간에 이만큼이면 의심(보일러 자동 보충은 짧게 끊어 들어감)
  // 변기·수전 의심: 소량 흐름(fixMaxL 이하, fixMinSec~fixMaxSec)이 다른 사용 없이 fixN번 연달아, 간격이 고르게(±fixJit) 나오면
  float fixMaxL = 1.0f; uint32_t fixMinSec = 3, fixMaxSec = 60, fixMaxGap = 3 * 3600; uint8_t fixN = 3; float fixJit = 0.35f;
  bool flowReal = true;       // 유량을 실제로 재는지(펄스·RS485). 압력 파형 방식이면 false → 유량 모양으로 판단하는 규칙(변기·보충수)은 끔
  float splitMaxLpm = 3.0f;   // (flowPos 1) 수전 신호 없이 이 밑의 일정한 흐름이 testQuietSec 이어지면 시험을 함(어느 쪽 흐름인지 가름)
  uint32_t openCheckSec = 10; // 수전 파형으로 연 뒤 압력 회복 확인 시점(초). 전동볼밸브 3~5초 + 여유
  // ---- 12/17 저녁 결정 ----
  // 무응답 큰 누수 잠금(설치 때 고객 선택): 0 안 고름(알림만) · 1 10분 뒤 잠금 · 2 30분 뒤 잠금 · 3 잠그지 않음
  //   대상: 분당 bigLeakLpm 이상 계속이면서 수전 신호 없이 시작한 흐름(설명 안 되는 흐름·큰 흐름·온수 쪽 누수).
  //   수전을 열고 시작한 긴 흐름(샤워 등)은 알림만(잠그지 않음)
  uint8_t noAnsLock = 0; float bigLeakLpm = 1.0f;
  bool awayUseLock = true;    // 집 비움 중 수전 신호 없이 시작한 흐름이 awayL을 넘으면 잠그고 잠금 유지(12/17 "집 비움 누수는 잠금 유지")
  // F2 보충수·온수 (flowPos 2)
  uint32_t mkMaxSec = 120; float mkMaxL = 2.0f, mkDiff = 0.5f;   // 보충수: 2분·2L 이하, F1-F2 평균 차이 0.5L/분 미만, 수전 신호 없음
  uint8_t mkLearnDays = 7, mkMinN = 3, mkAbsN = 6; float mkMinL = 1.0f, mkAbsL = 6.0f;  // 7일 배운 뒤 평소의 2배(최소 3번·1L), 배우기 전엔 6번·6L
  // (b8 1/2) 보충수 판정 보강: 그 흐름 동안 TS3가 mkThRise 넘게 오르면 온수로 봄(수전 신호를 놓친 짧은 온수 사용을 보충수로 세지 않음)
  //   평소 값 지키기: 평소의 2배를 넘은 날은 '평소'에 안 넣음(누수가 천천히 늘어도 평소가 따라 올라가지 않게). mkRelearn일 넘게 이어지면 새 평소로 받아들임
  bool mkTsRule = true; float mkThRise = 8.0f; bool mkFreeze = true; uint8_t mkRelearn = 14;
  //   배운 뒤 판단은 최근 3일 합으로(하루 1~2번뿐이라 하루 단위는 우연히 2배가 잦음): 3일 횟수 ≥ 평소 3일의 2배 + mkMarginN(그리고 mkMinN3 이상)
  //   또는 3일 양 ≥ 평소 3일의 2배 + mkMarginL. 배우기 전 7일은 예전처럼 하루 6번·6L
  bool mk3Day = true; uint8_t mkMinN3 = 5, mkMarginN = 3; float mkMarginL = 3.0f;
  //   평소 값: 처음 mkLearnDays일 평균, 그 뒤엔 평소의 1.5배+1번 안쪽인 날만 mkSlow일에 걸쳐 천천히 따라감(누수로 늘어난 날은 안 넣음)
  float mkSlow = 30.0f;
  //   갑자기 많이 늘면 3일을 기다리지 않게: 최근 12시간 보충 횟수 ≥ 평소 하루의 2배 + 2 (그리고 mkMinN12 이상)
  uint8_t mkMinN12 = 4;
  // (b8 1/2 대표 "넣어") 설치 항목 '보충 방식': 0 자동(기본) · 1 수동 · 2 모름(자동처럼 동작, 흐름으로 짐작만 해서 상태에 보고)
  //   수동 집: 수전 신호 없고 TS3 안 오르고 거의 다 보일러로 가는 F2 흐름은 길이·양과 상관없이 '수동 보충'으로 기록·셈(알림 기준은 보충수와 같음),
  //   그 흐름을 가르려는 잠금 시험은 안 함. mkManSec(15분) 넘게 이어지면 '보충 밸브를 열어 둔 채'일 수 있어 heat_leak(알림만), 그 뒤엔 예전 규칙 그대로
  uint8_t mkMode = 0; uint32_t mkManSec = 900;
  //   수동 보충은 가끔(1~3주) 한 번에 많이 채우므로 양·하루 기준은 안 씀: 최근 7일에 mkManN7번 이상 채우면 heat_leak(알림만)
  uint8_t mkManN7 = 3;
  uint8_t mkHidN = 3;         // 잠금 시험에서 보충수(압력이 멈춤)로 본 횟수가 24시간에 이만큼이면 heat_leak
  uint32_t hotSec = 300; float hotFrac = 0.8f;   // 수전 신호 없이 F2가 5분 넘게, 집 쪽 흐름의 80% 이상 → 온수 쪽인지 난방 쪽인지 가름
  float sigResetMax = 2.0f;   // 온수 잠금(닫힘 파형) 뒤 F2가 이보다 작게 계속되면 신호 없는 새 흐름으로 봄(보일러 점화 최소 유량 근처, 추정)
  float hotRise = 3.0f, hotAbs = 35.0f;          // 12/17 TS3(온수 출구): 그 흐름 동안 이만큼 오르거나, 이 온도 위에서 안 식으면 온수 쪽 누수(추정값)
  float leakFloor = 0.5f;     // 잠긴 압력이 이 밑이면 보일러가 아니라 누수(보일러는 제 압력 근처에서 그만 빨아들임, 추정)
  float boilMaxP = 2.2f;      // 멈춘 압력이 이 밑이면 보일러 보충(난방 압력 1~2bar 근처에서 멈춤, 추정). 위면 하강 속도로 가름(drawRate)
  float flatDrop = 0.015f; uint32_t flatSec = 30, obsMaxSec = 600;  // 하강 뒤 30초 동안 이만큼 안 빠지면 "멈춤"(한정된 양을 빨아감). 10분 지나도 빠지면 누수
  float drawRate = 0.3f;      // 멈추기 전 하강이 분당 이만큼 이상 빨랐으면 보일러 보충(일부만 빨고 멈춘 것 포함). 온도로 식는 하강은 이보다 느림(추정)
  // 온도센서: 있어야 할 센서(1 TS1·2 TS2·4 온수)가 tempFaultSec 넘게 안 읽히면 temp_fault(점검). 설치 때 찾은 센서로 정함
  uint8_t tsNeed = 0; uint32_t tempFaultSec = 300;
  // ---- 12/26 대표 결정 (b8) ----
  // 누수 잠금을 고객이 연 뒤 overrideSec(2시간)이 끝나기 relockWarnSec 전에 미리 알림. 0이면 끔. 잠금 동작은 그대로
  uint32_t relockWarnSec = 600;
  // 난방 오래 꺼짐(알림만, 실내 온도 센서 없음): TS2가 heatOffT2 밑인데 물을 안 쓰는 동안 TS3가 heatRise 넘게 오른 적(보일러 난방 점화)이
  //   heatOffSec 동안 없으면 heat_off. 집 비움 중엔 안 보냄. heatOffSec 0이면 끔. 값은 모의로 정한 추천값(실주택 확인 전)
  uint32_t heatOffSec = 8 * 3600; float heatOffT2 = 5.0f, heatRise = 6.0f;
};

// (b8) 난방 오래 꺼짐 찾기. 1분마다 TS3를 10칸에 담아, 물을 안 쓴 10분 동안 TS3가 heatRise 넘게 오르면 '난방 점화'로 봄.
//   TS2가 heatOffT2 밑으로 내려간 뒤(또는 마지막 점화 뒤) heatOffSec 동안 점화가 없으면 true(알림 낼 때)
struct HeatOff {
  float th[10]; bool dry[10]; uint8_t i = 0, n = 0; uint32_t lastMin = 0, lastBurn = 0, coldSince = 0;
  bool seen = false;   // 켠 뒤 점화를 한 번이라도 봤는지. 못 봤으면 TS3가 난방에 반응 안 하는 집일 수 있어 알림 안 냄(헛알림 막음, 상태에 보고)
  bool step(const Cfg& c, uint32_t t, float th3, float t2, bool waterOn, bool away) {
    if (!lastBurn) lastBurn = t;                                   // 켠 직후엔 기준 시간만큼 기다림
    if (!lastMin || t - lastMin >= 60) {
      lastMin = t;
      if (isnan(th3)) { n = 0; lastBurn = t; return false; }        // TS3가 없으면 판단 안 함
      th[i] = th3; dry[i] = !waterOn; i = (i + 1) % 10; if (n < 10) n++;
      float mn = 1e9f; bool allDry = true;
      for (int k = 0; k < n; k++) { if (th[k] < mn) mn = th[k]; if (!dry[k]) allDry = false; }
      if (allDry && th3 - mn >= c.heatRise) { lastBurn = t; seen = true; }   // 물 쓰는 중 오르는 건 온수 → 점화로 안 셈
    } else if (waterOn) dry[(i + 9) % 10] = false;
    if (!c.heatOffSec || !seen || away || isnan(t2) || t2 >= c.heatOffT2) { coldSince = 0; return false; }
    if (!coldSince) coldSince = t;
    uint32_t since = lastBurn > coldSince ? lastBurn : coldSince;   // 추워진 뒤부터 셈(여름·가을 내내 점화 없던 것은 안 셈)
    return t - since >= c.heatOffSec;
  }
};

struct Inputs {
  uint32_t t;      // 초 (epoch)
  uint8_t hour;    // 현지 시각(시)
  float q;         // L/분, <0 이면 유량계 오류
  float p;         // bar, 1초 평균. <0 이면 압력센서 오류
  float tc = NAN, th = NAN;  // 냉수(TS1)·TS3 보일러 온수 출구 배관 온도(℃). 센서 없으면 NAN
  float t2 = NAN;            // TS2 가장 추운 배관 온도(℃). 동파 판정에만 씀
  float q2 = NAN;            // F2 보일러 급수관 유량(L/분). 없으면 NAN
  bool away, trickle; float trickleLpm;
  bool cmdOpen;    // 고객앱 "열기"
  bool cmdTest;    // 고객앱 "지금 점검"
  bool ack;        // 고객앱 "쓰는 중이에요" (흐름이 멈출 때까지 유효)
  bool cmdClose;   // 고객앱 "아니요, 안 써요" → 바로 잠그고 압력시험
};

struct Out { uint8_t act; uint8_t alerts[6]; int na; float info; float rate; };   // rate: 잠금 뒤 압력 하락 속도(bar/분), 집 안 급수배관 누수 크기 판단용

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
  bool ovFromLeak = false, ovWarned = false;  // (b8) 이번 '열기'가 누수 잠금을 푼 것인지, 미리 알림을 보냈는지
  HeatOff heatOff;                            // (b8)
  // 온도 보정
  float k1 = 0, k2 = 0; int kn = 0;              // 냉수·온수 계수(bar/℃), 배운 구간 수
  double sAA = 0, sAB = 0, sBB = 0, sAP = 0, sBP = 0;
  float tcRef = NAN, thRef = NAN;                // 잠근 순간 온도
  uint32_t winT = 0; float winP = 0, winTc = NAN, winTh = NAN;  // 배우기 구간(10분)
  uint8_t unsure = 0;
  float tc10[10], th10[10];                      // 10분 온도 기록(pRef10과 같은 칸)
  float r30[30], r30c[30], r30h[30]; int i30 = 0, n30 = 0; // 잠긴 동안 30분(1분 간격) 보정 압력·온도
  // 동파 위험
  uint32_t coldSince = 0, coldLkSince = 0, trOk = 0, trLow = 0;
  bool trPrev = false; uint32_t trOn = 0; float trSum = 0; int trN = 0; float trBase = -1;   // 물 틀어둠: 실제 틀어 둔 양 배우기
  uint32_t heatSince = 0, heatOn = 0; uint8_t heatHits = 0; float heatSum = 0;            // 보일러 보충수
  uint8_t lastRes = 0; uint32_t lastResT = 0;   // 마지막 시험 결과(1 통과, 2 누수, 3 판정 보류)와 그 시각. 취소는 안 남김
  float heatBase = 0; uint32_t lastSplit = 0, lastBoilerSeen = 0;
  float epVol = 0; uint32_t fixT[4] = {0}; bool fixSmall[4] = {false}; uint8_t fixI = 0;   // 최근 흐름 4번: 시작 시각, 소량 여부                                    // 난방 누수로 판정된 일정한 보충수(L/분). 열린 동안 흐름에서 뺌
  uint32_t epOn = 0, epOff = 60, heatDay0 = 0; bool epCounted = false; uint8_t heatEps = 0;  // 잠긴 동안 보충 횟수
  float lastPc = 0;                              // 보정한 압력(상태 보고용)
  // ---- 12/17 저녁: F2·무응답 잠금·TS2 ----
  bool askBig = false, hotEp = false;            // 이번 확인 질문이 무응답 잠금 대상인지, 이번 흐름이 온수 쪽 누수로 알렸는지
  bool f2On = false, f2Sig = false; uint32_t f2Start = 0, f2Last = 0, f2N = 0; float f2Vol = 0, f2Diff = 0;   // F2 흐름 한 번
  uint8_t mkKind = 0; uint32_t mkKindT = 0;      // 마지막 F2 흐름 종류(1 보충수, 2 온수)와 끝난 시각(기록용)
  float mkLastL = 0, mkLastSec = 0;
  uint32_t mkDayIdx = 0; uint16_t mkDayN = 0, mkHidDay = 0; float mkDayL = 0;   // 오늘(24시간 칸) 보충수 횟수·양, 시험으로 본 보충 횟수
  uint16_t mkHistN[7] = {0}; float mkHistL[7] = {0}; uint8_t mkHistCnt = 0, mkHistI = 0;   // 지난 날들(평소 보충수)
  uint8_t mkHidRun = 0;                          // 시험에서 보충수로 본 것이 연달아 몇 번
  bool mkDayHigh = false; uint8_t mkSkip = 0;    // (b8) 오늘 평소의 2배를 넘었는지, 평소에서 뺀 날이 연달아 며칠
  uint16_t mkRecN[2] = {0, 0}; float mkRecL[2] = {0, 0};   // (b8) 어제·그제 보충 횟수·양(평소에서 뺀 날도 그대로)
  float mkBaseN = 0, mkBaseL = 0; bool mkBaseOk = false;      // (b8) 지켜 둔 평소 값(하루)
  uint32_t mkManTs[8] = {0}; uint8_t mkManI = 0;               // (b8) 최근 수동 보충 시각
  uint32_t mkAutoN = 0, mkFillN = 0, mkFirstT = 0;            // (b8) 자동 보충 같은 흐름·손으로 채운 것 같은 흐름 횟수(켠 뒤), 처음 본 시각
  // 보충 방식 짐작(모름 집용, 상태 보고만): 14일 넘게 보고 손 보충 같은 흐름 2번 이상이고 자동 같은 흐름의 2배 이상 = 수동, 자동 같은 흐름 5번 이상이고 손 보충 같은 흐름의 3배 이상 = 자동
  const char* mkGuess(uint32_t t) const {
    if (mkAutoN >= 5 && mkAutoN >= 3 * mkFillN) return "auto";
    if (mkFirstT && t - mkFirstT >= 14 * 86400u && mkFillN >= 2 && mkFillN >= 2 * mkAutoN) return "manual";
    return "unsure";
  }
  uint32_t mkTs[8] = {0}; uint8_t mkTi = 0;                   // (b8) 최근 보충 시각 8개(12시간 규칙)
  uint32_t mkHidTotal = 0, awayHoldOff = 0;      // 보충수로 본 잠금 총수(기록용), 집 비움 다시 잠그기를 미루는 시각(보일러가 물을 채우게)
  uint32_t obsT = 0; float obs[32]; uint8_t obsI = 0;   // 잠긴 채 압력이 빠진 뒤 지켜보기(보일러인지 누수인지)
  uint32_t hiT = 0;                              // 잠긴 압력이 기준 근처였던 마지막 시각(하강 속도 계산)
  bool splitHot = false;                         // 이번 시험은 "신호 없는 F2 흐름"을 가르려고 잠근 것
  uint32_t sdT = 0; float sdP = 0;               // 그 시험에서 압력이 빠지기 시작한 시각·압력
  uint32_t hotKnownT = 0, heatKnownT = 0;        // 온수 쪽 누수 / 난방(보충수 계속)으로 확인한 시각
  float f2Th0 = NAN, f2ThMax = NAN;              // F2 흐름 시작 때 TS3 온도, 그 뒤 최고값
  uint32_t tsBad[3] = {0, 0, 0};                 // 온도센서(TS1·TS2·온수)가 안 읽히기 시작한 시각
  float mkAvgN() const { if (mkBaseOk && c.mkFreeze) return mkBaseN; if (!mkHistCnt) return 0; float a = 0; for (int i = 0; i < mkHistCnt; i++) a += mkHistN[i]; return a / mkHistCnt; }
  float mkAvgL() const { if (mkBaseOk && c.mkFreeze) return mkBaseL; if (!mkHistCnt) return 0; float a = 0; for (int i = 0; i < mkHistCnt; i++) a += mkHistL[i]; return a / mkHistCnt; }
  // 24시간 칸 넘김: 지난 칸을 "평소"에 넣음(빠진 날은 0으로)
  void mkRoll(uint32_t t) {
    uint32_t idx = (t - schedBase) / 86400;
    while (mkDayIdx < idx) {
      mkRecN[1] = mkRecN[0]; mkRecL[1] = mkRecL[0]; mkRecN[0] = mkDayN; mkRecL[0] = mkDayL;
      // 최근 7일(기록용·배우는 동안 평소)
      mkHistN[mkHistI] = mkDayN; mkHistL[mkHistI] = mkDayL; mkHistI = (mkHistI + 1) % 7; if (mkHistCnt < 7) mkHistCnt++;
      if (c.mkFreeze) {   // (b8) 지켜 둔 평소 값
        if (!mkBaseOk) { if (mkHistCnt >= c.mkLearnDays) { float a = 0, b = 0; for (int i = 0; i < mkHistCnt; i++) { a += mkHistN[i]; b += mkHistL[i]; } mkBaseN = a / mkHistCnt; mkBaseL = b / mkHistCnt; mkBaseOk = true; } }
        else if (!mkDayHigh && mkDayN <= 1.5f * mkBaseN + 1) { mkBaseN += (mkDayN - mkBaseN) / c.mkSlow; mkBaseL += (mkDayL - mkBaseL) / c.mkSlow; mkSkip = 0; }
        else if (++mkSkip >= c.mkRelearn) {   // 2주 넘게 이어지면 새 평소(계절 바뀜 등). 그동안 알림은 하루 한 번씩 나갔음
          float a = 0, b = 0; for (int i = 0; i < mkHistCnt; i++) { a += mkHistN[i]; b += mkHistL[i]; } mkBaseN = a / mkHistCnt; mkBaseL = b / mkHistCnt; mkSkip = 0; }
      }
      mkDayN = 0; mkDayL = 0; mkHidDay = 0; mkDayIdx++; mkDayHigh = false;
    }
  }
  // 보충수 한 번(F2로 봄). 평소보다 횟수·양이 늘면 난방배관 의심(알림만)
  void mkEvent(Out& o, uint32_t t, float vol) {
    mkRoll(t); mkDayN++; mkDayL += vol; mkTs[mkTi] = t; mkTi = (mkTi + 1) % 8;
    bool learned = mkHistCnt >= c.mkLearnDays;
    bool high;
    if (learned && c.mk3Day) {   // (b8) 최근 3일 합
      float n3 = mkDayN + mkRecN[0] + mkRecN[1], l3 = mkDayL + mkRecL[0] + mkRecL[1];
      int n12 = 0; for (int i = 0; i < 8; i++) if (mkTs[i] && t - mkTs[i] < 12 * 3600) n12++;
      high = n3 >= fmaxf((float)c.mkMinN3, 6.0f * mkAvgN() + c.mkMarginN) || l3 >= fmaxf(c.mkMinL, 6.0f * mkAvgL() + c.mkMarginL) ||
             n12 >= fmaxf((float)c.mkMinN12, 2.0f * mkAvgN() + 2.0f);
    } else {
      float limN = learned ? fmaxf((float)c.mkMinN, 2.0f * mkAvgN()) : (float)c.mkAbsN;
      float limL = learned ? fmaxf(c.mkMinL, 2.0f * mkAvgL()) : c.mkAbsL;
      high = mkDayN >= limN || mkDayL >= limL;
    }
    if (high) { mkDayHigh = learned; o.info = mkDayN; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }
  }
  // 잠금 시험·집 비움 잠금 중 압력이 보일러 압력 근처에서 멈춤 = F2가 못 본 작은 보충수
  void mkHidden(Out& o, uint32_t t) {
    mkRoll(t); mkHidDay++; mkHidRun++; mkHidTotal++;
    // 보일러가 물을 더 받아야 하므로 열어 둠. 집 비움이면 10분 뒤 다시 잠그고 시험(난방 누수 의심이면 1시간 뒤: 밸브를 덜 돌림)
    awayHoldOff = t + (mkHidDay >= c.mkHidN ? 3600 : 600);
    if (mkHidRun >= c.heatTests || mkHidDay >= c.mkHidN) { o.info = mkHidDay; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }
  }
  float obsAgo(uint32_t k) const { return obs[(obsI + 32 - 1 - k) % 32]; }
  // 지켜보기: 1 누수, 2 보일러(멈춤), 0 더 봄
  //   멈춤 = 한정된 양을 빨아간 것(보일러 보충, 신호 없이 조금 받은 물). 계속 빠짐·0.5bar 밑 = 누수
  //   멈췄어도 압력이 높고 천천히 빠졌으면(온도로 식음 등) 원래 판정(누수/판정 보류)으로
  int obsJudge(uint32_t t, float pc, float refP) {
    if (!obsT) { obsT = t; for (int i = 0; i < 32; i++) obs[i] = pc; }
    obs[obsI] = pc; obsI = (obsI + 1) % 32;
    uint32_t el = t - obsT;
    if (pc < c.leakFloor) return 1;
    if (el < c.flatSec) return 0;
    float d = obsAgo(c.flatSec) - pc;
    if (d < c.flatDrop) {
      uint32_t te = t - c.flatSec; float dur = te > hiT ? (float)(te - hiT) : 1.0f;
      float rate = (refP - pc) / dur * 60.0f;
      return (pc <= c.boilMaxP || rate >= c.drawRate) ? 2 : 1;
    }
    return el >= c.obsMaxSec ? 1 : 0;
  }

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
  void go(uint8_t s, uint32_t t) { st = s; stSince = t; if (s != ST_HOLD) splitHot = false; sdT = 0; }
  float curTc = NAN, curTh = NAN;
  void doClose(Out& o, uint32_t t, float p) {
    o.act = ACT_CLOSE; valveOpen = false; p0 = p; tcRef = curTc; thRef = curTh; dropSince = 0; heatOn = 0; heatSum = 0;
    for (int i = 0; i < 10; i++) { pRef10[i] = p; tc10[i] = curTc; th10[i] = curTh; }
    n30 = 0; i30 = 0; winT = 0; obsT = 0; f2On = false;
  }
  // 전동볼밸브가 다 잠긴 뒤 호출: 잠그는 3~5초 동안의 압력이 아니라 "다 잠긴 압력"을 시험 기준으로 다시 잡음
  void closeDone(float p) {
    if (valveOpen || p <= 0 || st != ST_HOLD) return;
    p0 = p; for (int i = 0; i < 10; i++) pRef10[i] = p;
  }
  // 흐름 한 번이 끝날 때: 소량·짧은 흐름이 다른 사용 없이 고른 간격으로 fixN번 → 변기·수전 의심(알림만)
  void fixEpisode(Out& o, uint32_t t, uint32_t dur) {
    bool small = epVol <= c.fixMaxL && dur >= c.fixMinSec && dur <= c.fixMaxSec;
    fixT[fixI] = flowStart; fixSmall[fixI] = small; fixI = (fixI + 1) % 4;
    if (!small || !c.flowReal || c.fixN < 3 || c.fixN > 4) return;
    uint32_t ts[4]; for (int k = 0; k < c.fixN; k++) { int i = (fixI + 4 - c.fixN + k) % 4; if (!fixSmall[i] || !fixT[i]) return; ts[k] = fixT[i]; }
    float sum = 0, mn = 1e9, mx = 0;
    for (int k = 1; k < c.fixN; k++) { float g = (float)(ts[k] - ts[k - 1]); if (g > c.fixMaxGap || g < 60) return; sum += g; mn = fminf(mn, g); mx = fmaxf(mx, g); }
    float avg = sum / (c.fixN - 1);
    if (mx - avg <= avg * c.fixJit && avg - mn <= avg * c.fixJit) { o.info = avg / 60.0f; fire(o, AL_FIXTURE, t, 24 * 3600); }   // info: 평균 간격(분)
  }
  // 시험 끝: 3분 내내(80% 이상) 보충수가 보였으면 한 번 셈. 연달아 heatTests번이면 난방배관 누수 의심
  void heatEnd(Out& o, uint32_t t) {
    if (c.flowPos != 1) return;
    uint32_t dur = t - stSince;
    if (dur && heatOn * 10 >= dur * 8) {
      if (++heatHits >= c.heatTests) { o.info = heatSum / heatOn; heatBase = o.info; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }
    } else { heatHits = 0; if (heatOn * 10 < dur * 2) heatBase = 0; }   // 시험 동안 거의 안 흐름 = 보충수 멎음
    heatOn = 0; heatSum = 0;
  }
  void doOpen(Out& o, uint32_t t, bool bySig) { o.act = ACT_OPEN; valveOpen = true; openedAt = t; openedBySig = bySig; obsT = 0; }

  // 1초마다 호출. sigs: 지난 1초 동안 SigDetector 가 찾은 파형
  Out step(const Inputs& in, const Sig* sigs, int ns) {
    Out o = {ACT_NONE, {0}, 0, 0, 0};
    uint32_t t = in.t;
    curTc = in.tc; curTh = in.th;
    float pc = comp(in); lastPc = pc;
    float pc2ago = pHist[pHi];                 // 2~3초 전 압력
    pHist[pHi] = pc; pHi = (pHi + 1) % 3;
    if (!schedBase) schedBase = t;
    float qz = in.q - (c.flowPos == 1 ? heatBase : 0.0f);   // 난방 누수로 확인된 보충수는 "유량 0" 판단에서 뺌
    if (in.q >= 0 && qz < c.qZero) { if (!zeroSince) zeroSince = t; lastZero = t; } else zeroSince = 0;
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
    // 물 틀어둠: 켠 뒤 2분 흐름 평균을 틀어 둔 양으로 씀(배우기 전에는 고객 설정값). 그보다 늘어난 흐름만 사용·누수로 봄
    if (in.trickle && !trPrev) { trOn = t; trSum = 0; trN = 0; trBase = -1; }
    trPrev = in.trickle;
    if (in.trickle && trBase < 0 && in.q >= 0) {
      if (lastSig && t - lastSig < 30) { trOn = t; trSum = 0; trN = 0; }   // 배우는 중 수전을 쓰면 처음부터 다시
      trSum += q; trN++;
      if (t - trOn >= c.trickleLearnSec && trN) trBase = trSum / trN;
    }
    float trQ = (in.trickle && trBase >= 0) ? fmaxf(trBase, in.trickleLpm * 0.5f) : in.trickleLpm;
    float qEff = in.trickle ? fmaxf(0, q - trQ) : q;
    if (c.flowPos == 1 && heatBase > 0) qEff = fmaxf(0, qEff - heatBase);   // 난방 누수로 확인된 보충수는 집 쪽 흐름에서 뺌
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

    // ---- 온도센서 고장(12/17): 있어야 할 센서가 5분 넘게 안 읽히면 점검 알림. info = 1 TS1 · 2 TS2 · 3 온수 ----
    { const float tv[3] = {in.tc, in.t2, in.th};
      for (int k = 0; k < 3; k++) {
        if ((c.tsNeed >> k) & 1 && isnan(tv[k])) { if (!tsBad[k]) tsBad[k] = t; if (t - tsBad[k] >= c.tempFaultSec) { o.info = k + 1; fire(o, AL_TEMP_FAULT, t, 24 * 3600); } }
        else tsBad[k] = 0;
      } }
    // ---- 동파 위험 신호 (알림만, 밸브는 움직이지 않음). TS1·TS2 중 낮은 값(12/17) ----
    float tf = isnan(in.tc) ? in.t2 : (isnan(in.t2) ? in.tc : fminf(in.tc, in.t2));
    if (valveOpen && !isnan(tf) && tf < c.coldC) { if (!coldSince) coldSince = t; if (t - coldSince >= c.coldSec) { o.info = tf; fire(o, AL_COLD, t, 12 * 3600); } }
    else coldSince = 0;
    // (b8) 난방 오래 꺼짐(알림만). 12시간에 한 번
    { bool wOn = q >= c.qMin || (!isnan(in.q2) && in.q2 >= c.qMin);
      if (heatOff.step(c, t, in.th, in.t2, wOn, in.away)) { o.info = in.t2; fire(o, AL_HEAT_OFF, t, 12 * 3600); } }
    // 잠긴 채 배관이 차가워짐(집 비움 잠금·누수 잠금): 알림만. 열기·출동은 고객이 고름(자동으로 열지 않음)
    if (!valveOpen && st != ST_HOLD && !isnan(tf) && tf < c.coldC) {
      if (!coldLkSince) coldLkSince = t;
      if (t - coldLkSince >= c.coldLockedSec) { o.info = tf; fire(o, AL_COLD_LOCKED, t, 3 * 3600); }
    } else coldLkSince = 0;
    // 보일러 보충수(flowPos 1): 밸브가 잠겨 있는데 흐름이 오래 이어지면 난방배관 누수 의심. 시험 중은 아래 ST_HOLD에서 셈
    if (c.flowPos == 1 && c.flowReal && !valveOpen && st != ST_HOLD && in.q >= 0) {
      if (q >= c.qMin) { if (!heatSince) heatSince = t; if (t - heatSince >= c.heatSec) { o.info = q; if (fire(o, AL_HEAT_LEAK, t, 24 * 3600)) heatBase = q; } }
      else heatSince = 0;
    } else heatSince = 0;
    // 잠긴 동안(시험 포함) 보충이 들어온 횟수: 10초 넘게 흐르면 한 번, 1분 멎으면 끝
    if (c.flowPos == 1 && c.flowReal && !valveOpen && in.q >= 0) {
      if (q >= c.qMin) {
        epOn++; epOff = 0;
        if (epOn >= 10 && !epCounted) {
          epCounted = true;
          if (!heatDay0 || t - heatDay0 >= 24 * 3600) { heatDay0 = t; heatEps = 0; }
          if (++heatEps >= c.heatDayHits) { o.info = heatEps; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }
        }
      } else if (++epOff >= 60) { epOn = 0; epCounted = false; }
    } else { epOn = 0; epOff = 60; epCounted = false; }
    if (in.trickle && valveOpen && in.trickleLpm > 0 && in.q >= 0) {
      // 센서가 틀어 둔 물을 볼 수 있을 때만(배운 양이 qMin 이상). YF-B1은 분당 1L 안팎 밑을 못 봐서, 못 보는 양이면 이 알림은 끔
      float trB = trBase >= 0 ? trBase : in.trickleLpm;
      bool trSeen = trBase >= c.qMin;
      if (trSeen && in.q >= trB * 0.5f) { if (!trOk) trOk = t; trLow = 0; }
      else if (trSeen && in.q < trB * c.trickleStopFrac && trOk && t - trOk >= 60) {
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
    if (in.cmdOpen && (st != ST_OPEN && st != ST_OVERRIDE)) { ovFromLeak = (st == ST_LEAK_HELD); ovWarned = false; doOpen(o, t, false); go(ST_OVERRIDE, t); return o; }
    if (in.cmdOpen && st == ST_OPEN) { go(ST_OVERRIDE, t); }
    if (in.cmdClose && valveOpen) { doClose(o, t, in.p); awayLock = false; go(ST_LEAK_HELD, t); askT = 0; return o; }  // 고객 "잠그기" = 누수 잠금(고객이 "열기"로 품)

    switch (st) {
      case ST_OPEN:
      case ST_OVERRIDE: {
        // (b8) 누수 잠금을 고객이 연 뒤 2시간이 끝나기 10분 전 미리 알림(잠금 동작은 그대로: 끝나면 다음 잠금 시험에서 누수면 다시 잠금)
        if (st == ST_OVERRIDE && ovFromLeak && !ovWarned && c.relockWarnSec && c.relockWarnSec < c.overrideSec && t - stSince + c.relockWarnSec >= c.overrideSec) {
          ovWarned = true; o.info = c.relockWarnSec / 60.0f; lastFire[AL_RELOCK_SOON] = 0; fire(o, AL_RELOCK_SOON, t); }
        if (st == ST_OVERRIDE && t - stSince >= c.overrideSec) { go(ST_OPEN, t); ovFromLeak = false; }
        // 열린 뒤 압력 회복 확인(파형으로 연 경우)
        if (openedBySig && openedAt && t - openedAt == c.openCheckSec && !isnan(pSupply) && in.p < pSupply - 0.5f && qEff < c.qMin)
          fire(o, AL_VALVE_FAULT, t, 3600);
        // 평소 정지 압력 학습
        if (qEff < c.qMin && t - lastSig > 30) pSupply = isnan(pSupply) ? in.p : pSupply + (in.p - pSupply) * 0.01f;
        // ---- F2 보일러 급수(flowPos 2): 흐름 한 번씩 보충수/온수로 가름 ----
        bool f2ok = c.flowPos == 2 && c.flowReal && !isnan(in.q2) && in.q2 >= 0;
        float q2 = f2ok ? in.q2 : 0;
        if (f2ok && q2 >= c.qMin) {
          if (!f2On) { f2On = true; f2Start = t; f2Vol = 0; f2Diff = 0; f2N = 0; f2Sig = lastSig && t - lastSig <= 3; f2Th0 = in.th; f2ThMax = in.th; }
          if (!isnan(in.th)) { if (isnan(f2Th0)) f2Th0 = in.th; f2ThMax = isnan(f2ThMax) ? in.th : fmaxf(f2ThMax, in.th); }
          if (openSig && t - f2Start <= 3) f2Sig = true;    // 온수 수전을 막 엶
          // 온수를 잠갔는데(닫힘 파형) F2가 계속 흐름 → 여기서부터 신호 없는 새 흐름으로 봄(샤워 끝나자마자 이어진 보충수·누수)
          //   다른 수전을 잠가도 샤워가 계속이면 F2가 크므로(보일러 불 켜짐), 작은 흐름(sigResetMax 밑)일 때만 새로 봄
          if (f2Sig && lastCloseSig == t && t - f2Start > 3 && !(lastOpenSig + 3 >= t) && q2 < c.sigResetMax) { f2Start = t; f2Sig = false; f2Vol = 0; f2Diff = 0; f2N = 0; f2Th0 = in.th; f2ThMax = in.th; }
          f2Last = t; f2Vol += q2 / 60.0f; f2Diff += fmaxf(0, q - q2); f2N++;
          lastBoilerSeen = t;                                // 이 흐름은 변기·수전 판정에서 뺌
        }
        if (f2On && !isnan(in.th) && !isnan(f2ThMax)) f2ThMax = fmaxf(f2ThMax, in.th);   // (b8) 흐름 끝 10초 동안도 TS3를 봄(배관 온도가 늦게 오름)
        if (f2On && t - f2Last >= 10) {                      // F2 흐름 한 번 끝
          f2On = false;
          float dur = (float)(f2Last - f2Start + 1), diff = f2N ? f2Diff / f2N : 0;
          bool thUp = c.mkTsRule && !isnan(f2Th0) && !isnan(f2ThMax) && f2ThMax - f2Th0 >= c.mkThRise;   // (b8) TS3가 올랐으면 온수
          bool mk = !f2Sig && !thUp && diff < c.mkDiff && dur <= c.mkMaxSec && f2Vol <= c.mkMaxL;
          bool fill = !f2Sig && !thUp && diff < c.mkDiff && !mk && !(hotKnownT && t - hotKnownT <= 1800);   // (b8) 손으로 채운 것 같은 흐름(길거나 많음)
          if (!mkFirstT) mkFirstT = t;
          if (mk) { mkAutoN++; }
          if (fill) { mkFillN++; }
          bool man = c.mkMode == 1 && fill;
          mkKind = mk ? 1 : man ? 3 : 2; mkKindT = t; mkLastL = f2Vol; mkLastSec = dur;
          if (mk) mkEvent(o, t, f2Vol);
          if (man) {   // (b8) 수동 보충: 최근 7일 횟수로만
            mkRoll(t); mkManTs[mkManI] = t; mkManI = (mkManI + 1) % 8;
            int n7 = 0; for (int i = 0; i < 8; i++) if (mkManTs[i] && t - mkManTs[i] < 7 * 86400u) n7++;
            if (n7 >= c.mkManN7) { o.info = n7; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }
          }
        }
        if (f2ok) mkRoll(t);
        // 집 비움 누적에서 보충수처럼 보이는 F2 흐름(신호 없음, 2분 이내)은 뺌
        bool mkLike = f2On && !f2Sig && (t - f2Start <= c.mkMaxSec || (heatKnownT && t - heatKnownT <= 1800));   // 난방 쪽으로 확인된 흐름도 뺌
        bool now = qEff >= c.qMin;
        if (now && !flowing) { flowStart = t; startHadSig = (t - lastOpenSig <= 3) || (lastSig && t - lastSig <= 3); residSince = 0; }
        if (now && !flowing) epVol = 0;
        if (now) { lastFlow = t; epVol += qEff / 60.0f; }
        bool wasFlowing = flowing;
        flowing = now || (t - lastFlow < 10);  // 10초 이내 끊김은 이어진 것으로
        if (wasFlowing && !flowing && !(lastBoilerSeen >= flowStart)) fixEpisode(o, t, lastFlow - flowStart + 1);   // 흐름 한 번 끝(보일러 보충으로 확인된 건 뺌)
        if (openSig && flowing) startHadSig = true;  // 사용 중 다른 수전 열림
        if (!flowing) { askT = 0; acked = false; askBig = false; hotEp = false; }
        if (in.ack) acked = true;
        if (in.away) awayVol += fmaxf(0, qEff - (mkLike ? q2 : 0)) / 60.0f;

        // 큰 흐름
        if (qEff >= c.burstLpm) { if (!burstSince) burstSince = t; } else burstSince = 0;
        // 계단형 파형 = 바로 잠금. 큰 흐름이 이어지면 낮엔 확인 질문 뒤, 밤·집 비움엔 바로 잠금
        uint32_t rB = c.autoLock ? 3600 : c.reBurstSec, rF = c.autoLock ? 3600 : c.reFlowSec;
        if (stepSig && fire(o, AL_BURST, t, rB) && c.autoLock && st != ST_OVERRIDE) { doClose(o, t, in.p); go(ST_LEAK_HELD, t); return o; }
        if (burstSince && t - burstSince >= c.burstSec && !acked) {
          bool f = fire(o, AL_BURST, t, rB);
          if (f && !askT) askT = t;
          if (f && !startHadSig) askBig = true;
          bool now2 = night || in.away || (askT && t - askT >= c.burstAckSec);
          if (now2 && c.autoLock && st != ST_OVERRIDE) { fire(o, AL_PROTECT, t, 600); doClose(o, t, in.p); go(ST_LEAK_HELD, t); askT = 0; return o; }
        }
        // 집 비움 중 사용
        if (in.away && awayVol >= c.awayL) {
          // 12/17: 집 비움 중 수전 신호 없이 시작한 흐름이면 잠금 유지(사람이 없어 계속 샘). 수전을 열고 쓴 흐름은 사람이 온 것 → 알림만
          bool lockIt = c.autoLock || (c.awayUseLock && flowing && !startHadSig);
          if (fire(o, AL_AWAY_USE, t)) { if (lockIt && st != ST_OVERRIDE) { doClose(o, t, in.p); awayLock = false; go(ST_LEAK_HELD, t); askT = 0; return o; } }
        }
        if (flowing) {
          uint32_t dur = t - flowStart;
          // flowPos 2: 수전 신호 없이 F2가 hotSec 넘게(집 쪽 흐름 대부분이 F2) = 온수 쪽 누수 또는 난방 보충수가 계속.
          //   12/17 TS3: 출구 온도가 오르면(또는 뜨거운 채 안 식으면) 온수 쪽 누수 → 바로 알림
          //   안 오르면 난방 보충수일 가능성이 큼. 다만 작은 온수 누수는 보일러가 불을 안 켜 출구가 안 데워짐(점화 최소 유량, 추정 2L/분)
          //   → 짧게 잠가 봄: 압력이 보일러 압력 근처에서 멈추면 난방(알림만, 다시 엶), 계속 빠지면 온수 쪽 누수. TS3 없으면 이 시험만으로 가름
          bool f2Run = f2On && !f2Sig && q2 >= c.qMin && q2 >= c.hotFrac * qEff;
          bool thOk = !isnan(in.th) && !isnan(f2Th0);
          // 그 흐름 중 수전을 연 적이 있으면(샤워 등) 출구가 데워지는 게 당연 → TS3로 가르지 않음
          bool thHot = thOk && lastOpenSig < f2Start && (f2ThMax - f2Th0 >= c.hotRise || (in.th >= c.hotAbs && in.th >= f2Th0 - 1.0f));
          if (f2Run && thHot && !(hotKnownT && t - hotKnownT <= 1800) && t - f2Start >= 60) { hotKnownT = t; heatKnownT = 0; }   // 난방으로 봤어도 출구가 데워지면 온수 쪽으로 고침
          bool hotNow = f2Run && hotKnownT && t - hotKnownT <= 1800;
          bool heatNow = f2Run && !hotNow && heatKnownT && t - heatKnownT <= 1800;
          bool manWait = c.mkMode == 1 && f2Run && !hotNow && !heatNow && t - f2Start < c.mkManSec;   // (b8) 수동 집: 손 보충 중으로 봄
          if (manWait) hotEp = true;          // 손 보충 중엔 설명 안 되는 흐름 알림·무응답 잠금 대상에서 뺌(15분까지)
          if (f2Run && !hotNow && !heatNow && !manWait && t - f2Start >= c.hotSec) {
            if (st == ST_OPEN && !in.trickle && in.p > 0 && c.mkMode != 1) {
              if (!lastSplit || t - lastSplit >= 600) { lastSplit = t; doClose(o, t, in.p); awayLock = in.away; go(ST_HOLD, t); splitHot = true; return o; }
            } else if (thOk) { heatKnownT = t; o.info = q2; fire(o, AL_HEAT_LEAK, t, 24 * 3600); heatNow = true; }   // 못 잠금 + 출구 안 데워짐 → 난방 쪽(알림만)
            else hotNow = true;     // 못 잠금 + TS3 없음 → 온수 쪽 누수로 알림(더 큰 피해 쪽)
          }
          if (hotNow) {
            o.info = q2;
            if (fire(o, AL_HOT_LEAK, t, rF) || !askT) { if (!askT) askT = t; askBig = true; }
            hotEp = true;
          }
          if (heatNow) hotEp = true;   // 난방 보충수로 확인된 흐름: 설명 안 되는 흐름 알림·무응답 잠금 대상에서 뺌(난방은 알림만)
          // 열림 파형 없이 시작된 흐름
          if (!startHadSig && dur >= c.unexplSec && !hotEp) {
            bool f = fire(o, AL_UNEXPLAINED, t, rF);
            if (f && !askT) askT = t;
            if (f) askBig = true;
            if (f && (in.away || qEff >= c.bigLpm) && c.autoLock && st != ST_OVERRIDE) { doClose(o, t, in.p); go(ST_LEAK_HELD, t); return o; }
          }
          // 닫힘 파형 뒤 남은 작은 흐름
          // 난방 보충수로 확인된 흐름(heatNow)은 heat_leak 한 번만 알리고(알림만), 남은 흐름·장시간 흐름으로 거듭 알리지 않음
          if (heatNow) residSince = 0;
          else if (lastCloseSig > lastOpenSig && lastCloseSig >= flowStart && qEff < c.residualMax) {
            if (!residSince) residSince = lastCloseSig;
            if (t - residSince >= c.residualSec && fire(o, AL_RESIDUAL, t, rF) && !askT) askT = t;
          } else residSince = 0;
          // 장시간 흐름
          if (!heatNow && dur >= (night ? c.contNight : c.contDay) && fire(o, AL_CONTINUOUS, t, rF) && !askT) askT = t;
          // 확인 질문에 응답이 없으면 잠금
          if (askT && !acked && t - askT >= (night ? c.ackWaitNight : c.ackWaitDay) && c.autoLock && st != ST_OVERRIDE) {
            fire(o, AL_PROTECT, t, 600); doClose(o, t, in.p); go(ST_LEAK_HELD, t); askT = 0; return o;
          }
          // 무응답 큰 누수 잠금(고객이 설치 때 고른 시간). 수전 신호 없이 시작한 분당 1L 이상 흐름만
          uint32_t naSec = c.noAnsLock == 1 ? 600 : (c.noAnsLock == 2 ? 1800 : 0);
          if (naSec && askT && askBig && !acked && qEff >= c.bigLeakLpm && t - askT >= naSec && st != ST_OVERRIDE) {
            o.info = naSec / 60; fire(o, AL_PROTECT, t, 600); doClose(o, t, in.p); awayLock = false; go(ST_LEAK_HELD, t); askT = 0; return o;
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
        // flowPos 1: 수전 신호 없는 작은 흐름이 일정하게 이어지면(보충수가 계속 들어가거나 집 쪽 미세누수) 그대로 시험해서 가름.
        //   잠근 뒤에도 흐름이 보이면 보일러 쪽, 흐름은 멎고 압력이 빠지면 집 쪽 누수
        bool splitQuiet = c.flowPos == 1 && c.flowReal && flowing && qEff < c.splitMaxLpm && t - lastSig >= c.testQuietSec && t - flowStart >= c.testQuietSec;
        //   수전 신호 없이 시작된 흐름이 20초 넘게 이어져도 바로 시험(보일러 자동 보충은 짧게 끊어 들어가서, 정해진 시험만으로는 못 잡음). 10분에 한 번까지
        bool splitStart = c.flowPos == 1 && c.flowReal && flowing && !startHadSig && t - flowStart >= 20 && qEff < c.splitMaxLpm &&
                          t - lastSig >= 60 && (!lastSplit || t - lastSplit >= 600);
        if (splitStart && st == ST_OPEN && !in.trickle && in.p > 0 && !in.away) lastSplit = t;
        if (st == ST_OPEN && !in.trickle && in.p > 0 && !in.away && ((((quiet || splitQuiet) && due) || manual) || splitStart)) {
          doClose(o, t, in.p); awayLock = false; go(ST_HOLD, t); break;
        }
        // 집 비움 잠금: 집 비움 중 조용하면 잠그고 시험 → 통과하면 잠근 채 유지
        bool awayQuiet = (!flowing && zeroSince && t - zeroSince >= c.idleCloseAwaySec) ||
                         (c.flowPos == 1 && flowing && qEff < c.splitMaxLpm && t - lastSig >= c.idleCloseAwaySec && t - flowStart >= c.idleCloseAwaySec);
        if (st == ST_OPEN && in.away && !in.trickle && in.p > 0 && awayQuiet && t >= awayHoldOff) {
          doClose(o, t, in.p); awayLock = true; go(ST_HOLD, t); break;
        }
        // 계속 흘러서 시험을 못 함 → "지속 흐름" (물 틀어 둠 = 동파 주의 상태면 뺌)
        bool heatRun = c.flowPos == 2 && f2On && !f2Sig && heatKnownT && t - heatKnownT <= 1800;
        if (st == ST_OPEN && !in.trickle && due && t - lastZero >= c.noTestSec && !heatRun) {
          o.info = q; fire(o, AL_CONTINUOUS, t, rF);
        }
        break;
      }
      case ST_HOLD: {
        if (c.flowPos == 1 && in.q >= 0 && q >= c.qMin) { heatOn++; heatSum += q; if (heatOn >= 10) lastBoilerSeen = t; }
        // 신호 없는 F2 흐름을 가르는 시험은 이미 흐르는 물이 있어 빨리 빠지는 게 당연 → 그 흐름의 하강보다 갑자기 3배 넘게 빨라질 때만 수전 사용으로 봄
        //   (압력이 낮아진 뒤 수전을 열면 열림 파형이 약해 안 잡힐 수 있음. 누수·보충은 갈수록 느려지기만 함)
        bool fastNow = pc2ago - pc >= c.fastDrop;
        if (splitHot) {
          if (!sdT && p0 - pc >= 0.02f) { sdT = t; sdP = pc; }
          float el = sdT ? (float)(t - 2 - sdT) : 0;
          fastNow = fastNow && sdT && el >= 5 && (pc2ago - pc) / 2.0f > 3.0f * fmaxf(0.002f, (sdP - pc2ago) / el);
        }
        if (openSig || stepSig || fastNow) {                                   // 수전 사용(압력 급락) → 시험 취소, 바로 열기
          doOpen(o, t, true); go(ST_OPEN, t); awayLock = false; break;       //   (취소는 시험으로 치지 않음 → 다시 조용해지면 시험)
        }
        bool leakNow = false;
        if (c.flowPos == 2) {
          // 보일러가 밸브 뒤: 잠긴 물을 보일러가 빨면 압력이 보일러 압력 근처에서 멈춤, 누수면 계속 빠짐 → 빠진 뒤 지켜보고 가름
          if (!obsT && (pc >= p0 - 0.05f || !hiT || hiT < stSince)) hiT = t;
          if (obsT || p0 - pc >= c.holdDrop) {
            int j = obsJudge(t, pc, p0);
            if (j == 0) break;
            if (j == 2) {                                                    // 보충수(F2가 못 본 작은 흐름 포함)
              o.info = pc; obsT = 0; heatEnd(o, t); lastRes = 4; lastResT = t; lastTestDone = t; unsure = 0;
              mkHidden(o, t);
              if (splitHot) { mkFillN++; heatKnownT = t; o.info = mkHidDay; fire(o, AL_HEAT_LEAK, t, 24 * 3600); }   // (b8) 짐작용: 신호 없는 긴 보일러 쪽 흐름   // 보충수가 5분 넘게 계속 = 난방배관 누수 의심(알림만, 안 잠금)
              awayLock = false; doOpen(o, t, false); go(ST_OPEN, t);         // 잠근 채 두면 보일러가 물을 못 받음(겨울 난방 멈춤) → 엶
              break;
            }
            obsT = 0; leakNow = true;
          }
        } else {
          // 하강이 기준을 넘어도 2초 더 봄: 수전을 막 연 첫 1초는 "급락"이 아직 덜 보여 누수로 오판할 수 있음
          if (p0 - pc >= c.holdDrop && !dropSince) { dropSince = t; break; }
          if (p0 - pc < c.holdDrop) { dropSince = 0; }
          else if (t - dropSince < 2) break;
          leakNow = p0 - pc >= c.holdDrop;
        }
        if (leakNow) {                                                       // 아무도 안 여는데 (온도 보정한) 압력이 빠짐
          dropSince = 0;
          o.info = p0 - pc;
          float sw = fmaxf(fabsf(dT(in.tc, tcRef)), fabsf(dT(in.th, thRef)));
          if (!kReady() && sw > c.tUnstable && unsure + 1 < c.unsureMax) {
            // 온도가 크게 변하는 중이라 누수인지 식어서 빠진 건지 모름 → 열고 나중에 다시 시험
            unsure++; fire(o, AL_TEMP_UNSURE, t, 24 * 3600); lastRes = 3; lastResT = t;
            doOpen(o, t, false); go(ST_OPEN, t); lastSig = t; lastTestDone = t; awayLock = false; break;
          }
          unsure = 0;
          o.rate = (t > stSince) ? (p0 - pc) / (float)(t - stSince) * 60.0f : 0;   // bar/분
          if (splitHot) { hotKnownT = t; askT = 0; fire(o, AL_HOT_LEAK, t, 1800); }   // 신호 없는 F2 흐름 + 잠그니 계속 빠짐 = 온수 쪽 누수
          else fire(o, AL_HOLD_LEAK, t, 24 * 3600);
          lastRes = 2; lastResT = t;
          heatEnd(o, t);
          lastTestDone = t;
          // 12/17 21:13 대표 결정: 잠금 시험 중 누수면 집 비움 여부와 상관없이 잠근 채 두고 바로 알림. 여는 건 고객(앱 "열기" → ST_OVERRIDE)
          awayLock = false; go(ST_LEAK_HELD, t);
          break;
        }
        if (t - stSince >= c.holdSec) {                                      // 통과
          heatEnd(o, t); lastRes = 1; lastResT = t; mkHidRun = 0;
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
        if (!obsT && pc >= pMax10 - 0.05f) hiT = t;
        if (obsT || pMax10 - pc >= c.useDrop) {                                 // 파형 없이 빠짐
          if (c.flowPos == 2 && in.away) {                                      // 보일러가 잠긴 물을 빤 것인지 지켜봄
            int j = obsJudge(t, pc, pMax10);
            if (j == 0) break;
            obsT = 0;
            if (j == 2) { o.info = pc; mkHidden(o, t); doOpen(o, t, false); go(ST_OPEN, t); awayLock = false; break; }   // 보충수: 보일러가 물을 받게 열고, 조금 뒤 다시 잠금
          }
          o.info = pMax10 - pc;
          bool thermal = !kReady() && tSwing10 > c.tUnstable;                    // 못 배웠는데 온도가 크게 변함
          if (in.away && thermal) { fire(o, AL_TEMP_UNSURE, t, 24 * 3600); }
          else if (in.away) { o.rate = (pMax10 - pc) / 10.0f; fire(o, AL_CLOSED_DROP, t, 3600); go(ST_LEAK_HELD, t); break; }   // rate: 10분 사이 하강(bar/분, 대략)   // 12/17: 집 비움 중 누수면 잠금 유지(열기는 고객 앱에서)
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
