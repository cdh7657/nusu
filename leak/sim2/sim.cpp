// 누수감지기 v2 모의 시험: 집 배관 모형(밸브 열림/잠김, 수전, 누수)으로 core.h 판정을 돌려 본다.
// 모형 값(공급압·배관 탄성·수전 유량)은 가정이다. 실제 주택 성능으로 보고하지 않는다.
#include "../firmware/nusu_leak2/core.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <string>
#include <functional>

// LK-2.1 온도·동파 모형 (가정값). 잠긴 배관에서 압력 = 물량 변화 + 온도 변화(kc·ΔTc + kh·ΔTh)
struct Env {
  bool on = false;          // 온도 모형 사용
  bool sensors = true;      // 장치에 온도를 넣는지(false면 NAN = 보정 없는 v2.0과 같음)
  bool hotSensor = true;    // 온수 센서 유무
  double kc = 0.04, kh = 0.06;   // 실제(모형) 계수 bar/℃
  double freezeAt = -1, freezeRate = 0;  // 이 시각부터 잠긴 배관 압력이 시간당 이만큼 오름(바깥 노출 구간 결빙 가정)
  double tcFixed = NAN;     // 냉수 배관 온도 고정(저온 시험)
  bool trickle = false; double trickleQ = 0.5, trickleStopAt = -1;  // 물 틀어둠, 이 시각에 흐름이 멈춤(결빙 가정)
} E;
bool AUTOLOCK = false;
double RESPOND = -1;     // 첫 알림 뒤 이 분이 지나면 고객이 '안 써요(잠그기)'를 누름. -1이면 응답 없음   // 고객이 '이상 때 자동 잠금'을 켰는지 (기본 끔)
struct Therm { double tc = 15, th = 60, lastUseEnd = -1e9; bool hotUse = false; } TH;

struct Use { double tStart; double dur; double q; double rampMs; };  // 초, 초, L/분, 열림 시간(ms)

struct House {
  double Ps = 3.5;      // 공급압(bar)
  double k = 0.003;     // 열린 상태 마찰: p = Ps - k q^2
  double C = 0.10;      // 닫힌 배관 탄성(L/bar)
  double p = 3.5;
  bool valve = true;
  double hammer = 0;    // 닫힘 수격(감쇠)
};

struct Result { int alerts[AL_COUNT] = {0}; double first[AL_COUNT]; int closes = 0, opens = 0; double lostL = 0; };

Result run(const char* name, std::vector<Use> uses, double leakStart, double leakQ, double hours, bool away = false,
           double burstAt = -1, double burstQ = 0, bool quiet = false) {
  TH = Therm(); if (!std::isnan(E.tcFixed)) TH.tc = E.tcFixed;
  House h; Core core; core.c.autoLock = AUTOLOCK; SigDetector sd; std::mt19937 rng(3); std::normal_distribution<double> n(0, 0.003);
  Result r; for (int i = 0; i < AL_COUNT; i++) r.first[i] = -1;
  const uint32_t T0 = 1767000000; // 임의 시작 시각(자정 기준 가정)
  double accP = 0; int accN = 0; double qSec = 0; int qN = 0;
  double prevTap = 0; double firstAl = -1; bool responded = false;
  for (long ms = 0; ms < (long)(hours * 3600000); ms++) {
    double ts = ms / 1000.0;
    // 수전 요구 유량(밸브 열려 있다고 볼 때)
    double tap = 0;
    for (auto& u : uses) {
      if (ts >= u.tStart && ts < u.tStart + u.dur) {
        double e = (ts - u.tStart) * 1000.0; double f = e < u.rampMs ? e / u.rampMs : 1.0;
        double eEnd = (u.tStart + u.dur - ts) * 1000.0; if (eEnd < 80) f *= eEnd / 80.0;  // 닫힘 80ms
        tap += u.q * f;
      }
    }
    if (E.trickle && (E.trickleStopAt < 0 || ts < E.trickleStopAt)) tap += E.trickleQ;
    double dTc = 0, dTh = 0;
    if (E.on && ms % 100 == 0) {      // 0.1초마다 온도 갱신
      double room = 15 - 8 * std::exp(-std::pow(std::fmod(ts / 3600.0 + 24 - 4, 24) - 0, 2) / 18);  // 새벽 4시 무렵 보일러실 7℃까지 식음
      double tc0 = TH.tc, th0 = TH.th;
      if (tap > 0.5) TH.tc += (8 - TH.tc) * 0.02;            // 쓰는 동안 차가운 물(8℃)이 들어옴
      else TH.tc += (room - TH.tc) * (0.1 / 1800.0);           // 안 쓰면 실내 온도 쪽으로(시정수 30분)
      if (!std::isnan(E.tcFixed)) TH.tc = E.tcFixed;
      if (tap > 5) TH.th -= 0.1 * 0.02;                        // 큰 사용(샤워 등) → 온수통 식음
      if (TH.th < 60) TH.th = std::min(60.0, TH.th + 10.0 / 36000.0);  // 히터 재가열 시간당 10℃
      TH.th -= 1.0 / 36000.0;                                  // 열손실 시간당 1℃
      dTc = TH.tc - tc0; dTh = TH.th - th0;
    }
    double leak = ts >= leakStart && leakStart >= 0 ? leakQ : 0;
    if (burstAt >= 0 && ts >= burstAt) leak += burstQ;
    double qOut, qMeter;
    if (h.valve) {
      qOut = tap + leak;
      double target = h.Ps - h.k * qOut * qOut;
      if (prevTap > tap + 1.0) h.hammer += 0.15;           // 수전 닫힘 → 수격
      h.hammer *= 0.995;
      h.p += (target + h.hammer * std::sin(ms * 0.3) - h.p) * 0.2;
      qMeter = qOut;
    } else {
      // 닫힌 배관: 압력에 비례해 수전이 빼가는 양(오리피스) + 누수
      double frac = h.p > 0 ? std::sqrt(std::max(0.0, h.p) / h.Ps) : 0;
      qOut = (tap + leak) * frac;
      h.p -= (qOut / 60.0 / 1000.0) / h.C;   // L/ms → bar
      if (E.on) h.p += E.kc * dTc + E.kh * dTh;
      if (E.freezeAt >= 0 && ts >= E.freezeAt) h.p += E.freezeRate / 3600000.0;
      if (h.p < 0) h.p = 0;
      qMeter = 0;
    }
    prevTap = tap;
    r.lostL += leak * (h.valve ? 1.0 : std::sqrt(std::max(0.0, h.p) / h.Ps)) / 60000.0;
    double pm = h.p + n(rng);
    sd.openThr = sd.closeThr = core.valveOpen ? core.c.openThrOpen : core.c.openThrClosed;
    sd.feed((uint32_t)ms, (float)pm);
    accP += pm; accN++; qSec += qMeter; qN++;
    if (ms % 1000 == 999) {
      Inputs in; in.t = T0 + (uint32_t)(ts); in.hour = (uint8_t)(((long)ts / 3600) % 24);
      in.q = (float)(qSec / qN + std::normal_distribution<double>(0, 0.01)(rng)); if (in.q < 0) in.q = 0;
      in.p = (float)(accP / accN); in.away = away; in.trickle = E.trickle; in.trickleLpm = E.trickle ? (float)E.trickleQ : 0;
      if (E.on && E.sensors) { in.tc = (float)TH.tc; in.th = E.hotSensor ? (float)TH.th : NAN; } in.cmdOpen = false; in.cmdTest = false; in.ack = false; in.cmdClose = false;
      if (RESPOND >= 0 && firstAl >= 0 && !responded && ts >= firstAl + RESPOND * 60) { in.cmdClose = true; responded = true; }
      Out o = core.step(in, sd.out, sd.nout); sd.nout = 0;
      if (o.na && firstAl < 0 && (leakStart >= 0 || burstAt >= 0)) firstAl = ts;
      if (o.act == ACT_CLOSE) { h.valve = false; r.closes++; }
      if (o.act == ACT_OPEN) { h.valve = true; r.opens++; }
      for (int i = 0; i < o.na; i++) { r.alerts[o.alerts[i]]++; if (r.first[o.alerts[i]] < 0) r.first[o.alerts[i]] = ts; }
      accP = 0; accN = 0; qSec = 0; qN = 0;
    }
  }
  if (!quiet) {
    printf("%-44s", name);
    bool any = false;
    for (int a = 1; a < AL_COUNT; a++) if (r.alerts[a]) {
      any = true; printf(" %s x%d", ALERT_NAME[a], r.alerts[a]);
      if (leakStart >= 0 && r.first[a] >= leakStart) printf("(누수 후 %.0f분)", (r.first[a] - leakStart) / 60.0);
      else if (burstAt >= 0 && r.first[a] >= burstAt) printf("(터짐 후 %.1f분)", (r.first[a] - burstAt) / 60.0);
      else printf("(%02d:%02d)", (int)(r.first[a] / 3600) % 24, (int)(r.first[a] / 60) % 60);
    }
    if (!any) printf(" 알림 없음");
    printf(" | 밸브 잠금 %d·열림 %d", r.closes, r.opens);
    if (leakStart >= 0 || burstAt >= 0) printf(" | 샌 물 %.1fL", r.lostL);
    if (E.on && E.sensors) printf(" | 배운 계수 냉%.3f·온%.3f(%d구간)", core.k1, core.k2, core.kn);
    printf("\n");
  }
  return r;
}

std::vector<Use> day(int days) {
  std::vector<Use> v;
  for (int d = 0; d < days; d++) {
    double o = d * 86400.0;
    v.push_back({o + 7 * 3600, 480, 9, 400});            // 아침 샤워
    for (int i = 0; i < 8; i++) v.push_back({o + 7.2 * 3600 + i * 5400, 45, 6, 250});   // 변기
    for (int i = 0; i < 15; i++) v.push_back({o + 7.5 * 3600 + i * 3000, 25, 4, 300});   // 세면대·싱크대
    v.push_back({o + 12 * 3600, 600, 6, 200});           // 세탁기 급수 1
    v.push_back({o + 12.4 * 3600, 300, 6, 200});         // 세탁기 급수 2
    v.push_back({o + 19 * 3600, 900, 7, 500});           // 설거지(길게)
    v.push_back({o + 21.5 * 3600, 600, 9, 400});         // 저녁 샤워
    v.push_back({o + 23 * 3600, 30, 4, 300});
  }
  return v;
}

int main() {
  auto d2 = day(2);
  printf("== 기본(12/17 21:13 결정): 열린 상태 이상 신호는 알림만. 잠그고 시험하다 누수면 집 비움과 상관없이 잠근 채 두고 바로 알림(고객이 앱에서 열기) ==\n");
  printf("== 모형 가정: 공급압 3.5bar, 열린 상태 손실 0.003·q², 닫힌 배관 탄성 0.1L/bar, 수전 열림 0.2~0.5초 ==\n");
  run("정상 생활 2일", d2, -1, 0, 48);
  run("누수 분당 1L (낮 14:00 시작)", d2, 14 * 3600, 1.0, 48);
  run("누수 분당 1L (새벽 03:00 시작, 잠긴 동안)", d2, 27 * 3600, 1.0, 48);
  run("누수 분당 0.1L (처음부터)", d2, 0, 0.1, 30);
  run("누수 분당 0.02L (물방울, 처음부터)", d2, 0, 0.02, 30);
  run("배관 터짐 분당 20L (낮 15:00)", d2, -1, 0, 30, false, 15 * 3600, 20);
  run("배관 터짐 분당 20L (새벽 03:00, 잠긴 동안)", d2, -1, 0, 30, false, 27 * 3600, 20);
  // 집 비움: 사용 없음
  run("집 비움, 누수 없음", {}, -1, 0, 24, true);
  run("집 비움, 누수 분당 1L (10:00 시작)", {}, 10 * 3600, 1.0, 24, true);
  // 잠긴 상태에서 수전을 살살 연 경우(분당 2L, 열림 2초)
  std::vector<Use> gentle = {{3 * 3600 + 100, 60, 2, 2000}};
  run("새벽 잠금 중 수전을 살살 엶(분당 2L)", gentle, -1, 0, 5);
  auto bath = day(1); bath.push_back({17 * 3600, 540, 18, 400});
  run("낮 욕조 받기 분당 18L 9분(정상)", bath, -1, 0, 24);
  std::vector<Use> fast = {{3 * 3600 + 100, 60, 6, 300}};
  run("새벽 잠금 중 수전을 보통으로 엶(분당 6L)", fast, -1, 0, 5);

  printf("\n== LK-2.1 온도 모형 가정: 잠긴 배관 냉수 %.2f·온수 %.2f bar/℃, 보일러실 새벽 7℃까지 식음, 온수통 재가열 ==\n", 0.04, 0.06);
  auto d4 = day(4);
  E = Env(); E.on = true; E.sensors = false;
  run("겨울 생활 4일 · 온도센서 없음(v2.0)", d4, -1, 0, 96);
  E = Env(); E.on = true; E.hotSensor = false;
  run("겨울 생활 4일 · 냉수 센서만", d4, -1, 0, 96);
  E = Env(); E.on = true;
  run("겨울 생활 4일 · 냉수+온수 센서", d4, -1, 0, 96);
  E = Env(); E.on = true;
  run("겨울 · 냉수+온수 센서 · 누수 분당 0.1L(3일째 새벽)", d4, 2 * 86400 + 2 * 3600, 0.1, 96);
  E = Env(); E.on = true; E.freezeAt = 2 * 86400 + 1 * 3600; E.freezeRate = 0.6;
  run("겨울 · 잠긴 동안 바깥 구간 결빙(시간당 0.6bar 상승)", d4, -1, 0, 60);
  E = Env(); E.on = true; E.tcFixed = 2.0;
  run("보일러실 배관 2℃ (난방 꺼짐)", {}, -1, 0, 3);
  E = Env(); E.on = true; E.trickle = true; E.trickleStopAt = 3 * 3600;
  run("물 틀어둠 0.5L/분 · 새벽 3시에 흐름 멈춤", {}, -1, 0, 6);
  E = Env(); E.on = true; E.trickle = true;
  run("물 틀어둠 0.5L/분 · 계속 흐름(정상)", {}, -1, 0, 6);
  printf("\n== 자동 잠금 끔 · 고객이 첫 알림 뒤 N분에 '안 써요(잠그기)'를 누른 경우 ==\n");
  E = Env();
  for (double rm : {5.0, 15.0, 30.0}) {
    RESPOND = rm; char nm[96];
    snprintf(nm, sizeof nm, "[%2.0f분 뒤 응답] 누수 분당 1L (낮 14:00)", rm); run(nm, d2, 14 * 3600, 1.0, 48);
    snprintf(nm, sizeof nm, "[%2.0f분 뒤 응답] 배관 터짐 분당 20L (낮 15:00)", rm); run(nm, d2, -1, 0, 30, false, 15 * 3600, 20);
    snprintf(nm, sizeof nm, "[%2.0f분 뒤 응답] 배관 터짐 분당 20L (새벽 03:00)", rm); run(nm, d2, -1, 0, 30, false, 27 * 3600, 20);
  }
  RESPOND = -1;
  printf("\n== 고객이 '이상 때 자동 잠금'을 켠 경우 (비교) ==\n");
  E = Env(); AUTOLOCK = true;
  run("[자동 잠금 켬] 누수 분당 1L (낮 14:00 시작)", d2, 14 * 3600, 1.0, 48);
  run("[자동 잠금 켬] 배관 터짐 분당 20L (낮 15:00)", d2, -1, 0, 30, false, 15 * 3600, 20);
  run("[자동 잠금 켬] 배관 터짐 분당 20L (새벽 03:00)", d2, -1, 0, 30, false, 27 * 3600, 20);
  run("[자동 잠금 켬] 집 비움, 누수 분당 1L (10:00 시작)", {}, 10 * 3600, 1.0, 24, true);
  AUTOLOCK = false;
  E = Env(); E.on = true;
  // 배관이 단단하거나 온수통이 커서 온도 영향이 큰 집(계수 4~5배 가정)
  E = Env(); E.on = true; E.sensors = false; E.kc = 0.15; E.kh = 0.30;
  run("온도 영향 큰 집 · 겨울 4일 · 온도센서 없음", d4, -1, 0, 96);
  E = Env(); E.on = true; E.kc = 0.15; E.kh = 0.30;
  run("온도 영향 큰 집 · 겨울 4일 · 냉수+온수 센서", d4, -1, 0, 96);
  E = Env(); E.on = true; E.kc = 0.15; E.kh = 0.30;
  run("온도 영향 큰 집 · 냉수+온수 · 누수 0.1L/분(3일째)", d4, 2 * 86400 + 2 * 3600, 0.1, 96);
}
