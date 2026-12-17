// LK-2.3 벤치판 보조 로직 (아두이노와 무관한 순수 C++ — leak/sim3 에서 모의 시험)
//
// 1) valveLevels : 밸브 종류별 릴레이 출력. 분리형 구동기(밸콘 AT12-3T)는 신호를 "계속" 유지해야 잠김이 유지된다
// 2) FlowPulse   : 유량센서 YF-B1 펄스 → L/분. 센서가 실제로 펄스를 보낸 뒤부터만 "유량계 있음"으로 본다
// 3) SecLog      : 물을 안 쓸 때 압력을 1초마다 모아 묶음으로 올림(묶음 끊는 규칙)
#pragma once
#include <stdint.h>
#include <math.h>

// ---------------- 1) 밸브 출력 ----------------
// type 0: 일체형 3선식(옛 방식). IN1=닫힘 선, IN2=열림 선. 정해진 시간만 전기를 주고 둘 다 끔(밸브가 그 자리에 섬)
// type 1: 분리형 구동기 AT12-3T + 볼밸브(12/16 결정). IN1 하나만 씀.
//         배선: 구동기 흰색(제어) ← 릴레이 NC1, COM1 ← +12V. 릴레이 꺼짐 = 흰색에 12V = 열림, 릴레이 켜짐 = 닫힘
//         → 잠근 동안 IN1을 계속 켜 둔다. 끄면 다시 열린다(전기가 끊겨도 열림 = 물이 안 끊기는 쪽)
//         IN2는 쓰지 않음(예비). swap=1이면 NO1에 물린 경우(켜짐 = 열림)
// 반환: in1, in2 = 릴레이를 "켤지"(액티브 레벨 변환은 호출 쪽)
static inline void valveLevels(uint8_t type, bool swap, bool targetOpen, bool moving, bool& in1, bool& in2) {
  if (type == 1) {
    in1 = swap ? targetOpen : !targetOpen;   // 움직이는 중이든 다 움직였든 같은 출력을 유지
    in2 = false;
    return;
  }
  if (!moving) { in1 = false; in2 = false; return; }   // 다 돌았으면 둘 다 끔
  bool openWire = targetOpen != swap;                   // 기본: 열림 = IN2, 닫힘 = IN1
  in2 = openWire; in1 = !openWire;
}

// ---------------- 2) 유량센서 펄스 ----------------
// YF-B1: 판매처 값 약 660펄스/L (F = 11 × Q[L/분]). 실제 값은 벤치에서 물을 받아 무게로 맞춤(cfg flowPpl)
// 센서를 안 꽂은 벤치에서도 그대로 쓰도록: 한 번이라도 1초에 armPulses 이상 들어오기 전까지는 "유량계 없음"
// (그동안은 압력 파형으로 물 사용을 판단하는 기존 방식). GPIO7은 20kΩ로 GND에 묶여 있어 안 꽂으면 펄스 0
struct FlowPulse {
  float ppl = 660.0f;       // 펄스/L
  uint16_t armPulses = 5;   // 이만큼 한 번 들어오면 센서 있음으로 봄(약 0.45 L/분)
  bool seen = false;        // 센서 펄스를 본 적 있음
  uint32_t total = 0;       // 켜진 뒤 펄스 합
  // 1초 동안 센 펄스 → L/분. 센서를 본 적 없으면 -2(아직 없음)
  float update(uint32_t pulses, float sec = 1.0f) {
    total += pulses;
    if (!seen && pulses >= armPulses) seen = true;
    if (!seen) return -2.0f;
    if (sec <= 0 || ppl <= 0) return -1.0f;
    return pulses / sec * 60.0f / ppl;
  }
  float liters() const { return ppl > 0 ? total / ppl : 0; }
};

// ---------------- 3) 물 안 쓸 때 1초 압력 기록 ----------------
// 한 묶음 = 끊김 없는 1초 값들. 이럴 때 묶음을 끊고 올림:
//   물을 쓰기 시작함 / 1초가 빠짐(통신이 오래 막힘 등) / 밸브 목표가 바뀜(열림↔잠김) / 묶음이 가득 참
// 값은 mbar 정수(int16, 0.001bar). 압력 오류는 -32768 → 올릴 때 null
struct SecLog {
  static const int MAX = 300;      // 5분
  static const int PRE = 10;       // 기록을 시작할 때 앞에 붙일 직전 10초(잠금 전 압력)
  int16_t v[MAX]; int16_t q[MAX]; int16_t q2[MAX]; int n = 0;   // v: 압력 mbar, q: 유량 L/분×100, q2: 보일러 급수관 F2(같은 단위, 없으면 -1)
  uint32_t t0 = 0, last = 0;
  bool vOpen = true; uint8_t st = 0;
  float tc0 = NAN, th0 = NAN, t20 = NAN;   // 묶음 첫 초의 배관 온도(TS1·온수·TS2)
  uint16_t batch = 60;             // 이만큼 모이면 올림(초, cfg secBatch)
  uint32_t lost = 0;               // 올리지 못하고 버린 값 수(상태 보고용)
  int16_t pv[PRE], pq[PRE], pq2[PRE]; uint32_t pt[PRE]; int pi = 0;   // 기록 안 하는 동안에도 늘 채우는 직전 10초

  static int16_t mb(float p) { int32_t m = (p < 0 || isnan(p)) ? -32768 : (int32_t)lrintf(p * 1000.0f); return (int16_t)(m > 32767 ? 32767 : m); }
  static int16_t cq(float x) { int32_t m = (x < 0 || isnan(x)) ? -1 : (int32_t)lrintf(x * 100.0f); return (int16_t)(m > 32767 ? 32767 : m); }
  // 매초 부름(기록 여부와 상관없이)
  void ring(uint32_t t, float p, float qq, float qb = NAN) { pt[pi] = t; pv[pi] = mb(p); pq[pi] = cq(qq); pq2[pi] = cq(qb); pi = (pi + 1) % PRE; }
  // 이번 1초 값을 넣기 전에 지금까지 묶음을 올려야 하는지 (logNow: 지금 기록할 때인지)
  bool needFlush(uint32_t t, bool logNow, bool valveOpen) const {
    if (!n) return false;
    return !logNow || t != last + 1 || valveOpen != vOpen;
  }
  void add(uint32_t t, float p, float qq, bool valveOpen, uint8_t state, float tc = NAN, float th = NAN, float qb = NAN, float t2 = NAN) {
    if (!n) {
      t0 = t; vOpen = valveOpen; st = state; tc0 = tc; th0 = th; t20 = t2;
      // 새 묶음이면 바로 앞 초들(링)이 이어져 있는 만큼 앞에 붙임 → 잠금 직전 압력이 남음
      int k = 0; while (k < PRE && k < MAX - 1) { int i = (pi + PRE - 1 - k) % PRE; if (pt[i] != t - 1 - k || pt[i] <= last) break; k++; }   // 이미 올린 초는 다시 안 붙임
      for (int m = k; m >= 1; m--) { int i = (pi + PRE - m) % PRE; v[n] = pv[i]; q[n] = pq[i]; q2[n] = pq2[i]; n++; }
      t0 = t - k;
    }
    if (n >= MAX) return;          // 호출 쪽이 full()이면 먼저 올림
    v[n] = mb(p); q[n] = cq(qq); q2[n] = cq(qb); n++; last = t;
  }
  bool anyQ() const { for (int i = 0; i < n; i++) if (q[i] > 0) return true; return false; }
  bool anyQ2() const { for (int i = 0; i < n; i++) if (q2[i] >= 0) return true; return false; }   // F2가 있으면(0 포함) 올림
  bool full() const { return n >= (batch < MAX ? (batch ? batch : 1) : MAX); }
  void clear() { n = 0; }
};
