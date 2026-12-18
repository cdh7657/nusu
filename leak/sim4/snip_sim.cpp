// LK-2.3b6 수전 패턴 조각 모의시험 (12/18)
// 펌웨어와 같은 코드(core.h SigDetector, snip.h 자르기·특징값)를 PC에서 돌린다.
// 배관·수전·센서 모형의 숫자(배관 길이별 관성·탄성, 수전 열림 곡선, 잡음, YF-B1)는 모두 가정이다.
// 실물 벤치 결과가 아니다. 서버 대조는 "가장 가까운 등록 패턴" 한 가지 방식만 흉내 낸다.
//   빌드: g++ -O2 -o snip_sim leak/sim4/snip_sim.cpp && ./snip_sim
#include "../firmware/nusu_leak2/core.h"
#include "../firmware/nusu_leak2/snip.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <string>
#include <algorithm>

static const int FS = 4000;
static const int RING = 40000;

struct Tap {            // 수전 하나 (벤치 시험 배치 A~E)
  const char* name;
  int type;             // 0 볼밸브(1/4회전), 1 가로꼭지(여러 바퀴), 2 호스 끝(반쯤)
  double lenM;          // 압력센서에서 수전까지 배관 길이(m)
  double kv;            // 다 열었을 때 (L/초)/√bar
};
// 벤치 배치 (벤치 준비 문서 '수전 패턴 구분 시험'): A·B 같은 볼밸브, C·D 같은 가로꼭지, E 호스
static const Tap TAPS[5] = {
  {"A 볼밸브 가까이", 0, 0.4, 0.25}, {"B 볼밸브 멀리", 0, 1.2, 0.25},
  {"C 가로꼭지 가까이", 1, 0.4, 0.10}, {"D 가로꼭지 멀리", 1, 1.2, 0.10},
  {"E 호스 반쯤", 2, 1.8, 0.08}};   // 볼밸브·호스 kv 는 끝에 단 배수 호스 저항 포함

struct Env { double ps = 3.0, noise = 0.008, lsb = 0.004; uint32_t seed = 1; };

// 배관 모형(가정): 공급(감압밸브 뒤 일정압) → 공급 배관(관성 I0, 손실 R0) → 센서 마디(탄성 CS)
//   → 수전 가지(길이에 비례한 관성·탄성·손실) → 수전 끝 마디(탄성 CT) → 수전 Kv(t)·√p
struct Pipe {
  double I0 = 0.40, R0 = 15, CS = 2.0e-4, RL = 8.0;   // bar·s²/L, bar·s²/L², L/bar, bar·s/L(관 벽 감쇠)
  double I1, R1, CT;
  double q0 = 0, q1 = 0, pS, pT;
  void init(const Tap& t, double ps) { I1 = 0.057 * t.lenM + 0.01; R1 = 3.0 * t.lenM + 0.5; CT = 3.5e-5 * t.lenM + 1e-5; pS = pT = ps; q0 = q1 = 0; }
  double step(double ps, double kv, double dt) {   // 출력: 센서 압력(bar). 수전 유량 L/초는 lastQ
    for (int k = 0; k < 4; k++) {
      double h = dt / 4;
      double qo = kv * std::sqrt(std::max(pT, 0.0));
      q0 += h * (ps - pS - R0 * q0 * std::fabs(q0) - RL * q0) / I0;
      q1 += h * (pS - pT - R1 * q1 * std::fabs(q1) - RL * q1) / I1;
      pS += h * (q0 - q1) / CS;
      pT += h * (q1 - qo) / CT;
      lastQ = qo;
    }
    return pS;
  }
  double lastQ = 0;
};

// 열림 곡선(가정): 볼밸브는 돌린 각의 제곱, 꼭지·호스는 돌린 만큼 거의 비례
static double openFrac(int type, double x) { x = std::min(1.0, std::max(0.0, x)); return type == 0 ? x * x : x; }

struct Ev {                // 잡힌 조각 하나
  int tap; bool fast; bool open; double ps;
  bool found = false; uint32_t tMs = 0; SnipFeat f; SnipFlow fl;
};

// 한 번의 "열고 6초 뒤 닫기"를 4,000회/초로 흉내 내고 펌웨어 경로(링버퍼 → 4개 평균 → SigDetector → 자르기 → 특징)를 돌림
struct Bench {
  Env E; std::mt19937 rng; std::normal_distribution<double> N01{0, 1};
  std::vector<int16_t> ring = std::vector<int16_t>(RING); uint32_t ringN = 0;
  SigDetector sd; Pipe pipe;
  int falseSig = 0, lostCut = 0;
  Bench(const Env& e) : E(e), rng(e.seed) { sd.openThr = sd.closeThr = 0.012f; }
  double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
  void cut(const Sig& sg, uint32_t base, int ti, bool fast, double T0, double HOLD, double tOpen, double tClose, std::vector<Ev>& out) {
    double evT = ((double)sg.tMs * 4 - (double)base) / FS;
    if (getenv("DBG")) fprintf(stderr, "sig type %d evT %.3f mag %.3f dur %d\n", sg.type, evT, sg.mag, sg.durMs);
    bool isOpen = sg.type == SIG_OPEN || sg.type == SIG_STEP;
    bool inOpen = evT > T0 - 0.2 && evT < T0 + tOpen + 1.6, inClose = evT > T0 + HOLD - 0.2 && evT < T0 + HOLD + tClose + 1.6;
    if (!(isOpen ? inOpen : inClose)) { falseSig++; return; }
    for (auto& o : out) if (o.open == isOpen) return;   // 같은 열림(닫힘)의 두 번째 파형(천천히 열 때 나뉨)은 첫 조각에 들어 있음
    int16_t buf[SNIP_N];
    if (!snipCut(ring.data(), RING, ringN, sg.tMs * 4 - SNIP_PRE * 4, SNIP_N, 4, buf)) { lostCut++; return; }
    Ev e; e.tap = ti; e.fast = fast; e.open = isOpen; e.ps = E.ps; e.found = true; e.tMs = sg.tMs;
    e.f = snipFeatures(buf, SNIP_N, SNIP_PRE, SNIP_SCALE);
    out.push_back(e);
  }
  // 반환: 이 시도에서 나온 조각들(열림·닫힘)
  std::vector<Ev> run(int ti, bool fast) {
    const Tap& T = TAPS[ti];
    pipe.init(T, E.ps);
    double tOpen = T.type == 0 ? (fast ? 0.06 : 0.50) : T.type == 1 ? (fast ? 0.25 : 1.5) : (fast ? 0.20 : 1.2);
    tOpen *= U(0.75, 1.25);                                     // 사람마다·매번 다름
    double tClose = tOpen * U(0.8, 1.2);
    double ext = T.type == 0 ? U(0.95, 1.0) : T.type == 1 ? U(0.85, 1.0) : U(0.45, 0.55);   // 얼마나 열었나
    const double T0 = 3.0, HOLD = 6.0, TEND = T0 + HOLD + tClose + 5.0;
    uint32_t base = ringN;
    double yf = 0, pulses = 0; std::vector<int32_t> qMs; std::vector<float> qv, qb;
    double acc4 = 0; int n4 = 0; uint32_t msBase = base / 4;
    std::vector<Ev> out;
    std::vector<std::pair<Sig, uint32_t>> pend;   // 잡힌 파형과 그때의 ringN
    int nSteps = (int)(TEND * FS);
    for (int s = 0; s < nSteps; s++) {
      double t = (double)s / FS, x = 0;
      if (t >= T0 && t < T0 + HOLD) x = (t - T0) / tOpen;
      else if (t >= T0 + HOLD) x = 1.0 - (t - T0 - HOLD) / tClose;
      double kv = T.kv * ext * openFrac(T.type, x);
      double p = pipe.step(E.ps, kv, 1.0 / FS);
      double meas = p + E.noise * N01(rng);
      meas = std::round(meas / E.lsb) * E.lsb;                 // ADC 한 칸
      double q = meas * 2000; q = std::max(-32768.0, std::min(32767.0, q));
      ring[ringN % RING] = (int16_t)std::lrint(q); ringN++;
      // YF-B1: 회전자 늦음 0.3초, 0.8L/분 밑은 안 돎, 660펄스/L
      double lpm = pipe.lastQ * 60; yf += (lpm - yf) * (1.0 / FS) / 0.3;
      if (yf >= 0.8) pulses += yf / 60.0 * 660 / FS;
      acc4 += meas; if (++n4 == 4) {
        uint32_t ms = (ringN) / 4;   // 이 1kHz 값의 시각(ms, ringN/4 기준)
        sd.feed(ms, (float)(acc4 / 4)); acc4 = 0; n4 = 0;
        for (int i = 0; i < sd.nout; i++) pend.push_back({sd.out[i], ringN});
        sd.nout = 0;
        // 펌웨어처럼 뒤 2.5초가 다 모이면 바로 자름(링 10초 안)
        for (size_t k = 0; k < pend.size(); ) {
          if (ringN >= pend[k].first.tMs * 4 + (SNIP_N - SNIP_PRE) * 4) { cut(pend[k].first, base, ti, fast, T0, HOLD, tOpen, tClose, out); pend.erase(pend.begin() + k); }
          else k++;
        }
        if ((ms - msBase) % 1000 == 0 && ms > msBase) {   // 1초 유량값(펌웨어 1초 루프와 같음)
          double c = std::floor(pulses); pulses -= c;
          qMs.push_back((int32_t)ms); qv.push_back((float)(c / 660.0 * 60)); qb.push_back(NAN);
        }
      }
    }
    // 유량 특징은 5.5초 뒤 1초 유량까지 모아서 계산(펌웨어도 그만큼 기다렸다 올림)
    for (auto& e : out) {
      std::vector<int32_t> rel; for (auto m : qMs) rel.push_back((int32_t)m - (int32_t)e.tMs);
      e.fl = snipFlow(rel.data(), qv.data(), qb.data(), (int)rel.size());
    }
    return out;
  }
};

// 서버 대조 흉내: 특징을 표준화해 가장 가까운 등록 조각의 수전·속도를 답으로
static std::vector<double> vec(const Ev& e) {
  double mag = std::max(1e-3, (double)std::fabs(e.f.dp));
  double dq = (!std::isnan(e.fl.q1) && !std::isnan(e.fl.q0)) ? std::fabs(e.fl.q1 - e.fl.q0) : 0;
  return {
    mag / e.f.p0,                         // 공급압으로 나눈 압력 변화
    std::log(1.0 + e.f.t1090),            // 변화 시간
    std::log(1e-3 + e.f.slope / e.f.p0),  // 가장 빠른 변화
    e.f.over / mag,                       // 넘침 비율
    e.f.osc / mag,                        // 흔들림 비율
    e.f.oscMs ? 1000.0 / e.f.oscMs : 0,   // 흔들림 주파수(Hz)
    std::log(1.0 + e.f.settleMs),
    dq / std::sqrt(e.f.p0),               // 유량 변화(√공급압으로 나눔)
  };
}
struct Acc { int n = 0, tapOk = 0, spdOk = 0, both = 0; int conf[5][5] = {}; };
static Acc classify(const std::vector<Ev>& reg, const std::vector<Ev>& test) {
  Acc a; int D = 8; std::vector<double> mu(D, 0), sd(D, 0);
  for (auto& r : reg) { auto v = vec(r); for (int k = 0; k < D; k++) mu[k] += v[k]; }
  for (int k = 0; k < D; k++) mu[k] /= reg.size();
  for (auto& r : reg) { auto v = vec(r); for (int k = 0; k < D; k++) sd[k] += (v[k] - mu[k]) * (v[k] - mu[k]); }
  for (int k = 0; k < D; k++) sd[k] = std::sqrt(sd[k] / reg.size()) + 1e-9;
  for (auto& t : test) {
    auto v = vec(t); double best = 1e18; const Ev* b = nullptr;
    for (auto& r : reg) {
      if (r.open != t.open) continue;
      auto w = vec(r); double d = 0; for (int k = 0; k < D; k++) { double z = (v[k] - w[k]) / sd[k]; d += z * z; }
      if (d < best) { best = d; b = &r; }
    }
    if (!b) continue;
    a.n++; a.conf[t.tap][b->tap]++;
    bool to = b->tap == t.tap, so = b->fast == t.fast;
    a.tapOk += to; a.spdOk += so; a.both += to && so;
  }
  return a;
}

static void collect(Bench& B, int nPerSpeed, std::vector<Ev>& out, int& tries, int& lost) {
  for (int ti = 0; ti < 5; ti++) for (int sp = 0; sp < 2; sp++) for (int r = 0; r < nPerSpeed; r++) {
    auto ev = B.run(ti, sp == 0); tries += 2; lost += 2 - (int)ev.size();
    for (auto& e : ev) out.push_back(e);
  }
}
static double pct(int a, int b) { return b ? 100.0 * a / b : 0; }

static void printAcc(const char* title, const Acc& a, bool conf) {
  printf("   %s: 조각 %d개 · 수전 맞힘 %.0f%% · 세게/천천히 맞힘 %.0f%% · 둘 다 %.0f%%\n", title, a.n, pct(a.tapOk, a.n), pct(a.spdOk, a.n), pct(a.both, a.n));
  if (!conf) return;
  printf("      실제\\답    A   B   C   D   E\n");
  for (int i = 0; i < 5; i++) { printf("      %c       ", 'A' + i); for (int j = 0; j < 5; j++) printf("%4d", a.conf[i][j]); printf("\n"); }
  auto pair = [&](int x, int y) { int tot = 0, ok = 0; for (int i : {x, y}) for (int j = 0; j < 5; j++) { tot += a.conf[i][j]; if (j == i) ok += a.conf[i][j]; } return pct(ok, tot); };
  printf("      같은 제품 둘: A·B %.0f%%, C·D %.0f%% (종류만 맞으면 되는 '다른 종류' 기준은 아래)\n", pair(0, 1), pair(2, 3));
  int tot = 0, ok = 0; auto grp = [](int i) { return i <= 1 ? 0 : i <= 3 ? 1 : 2; };
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) { tot += a.conf[i][j]; if (grp(i) == grp(j)) ok += a.conf[i][j]; }
  printf("      종류(볼밸브·꼭지·호스) 맞힘 %.0f%%\n", pct(ok, tot));
}

int main() {
  printf("LK-2.3b6 수전 패턴 조각 모의시험 (2026-12-18)\n");
  printf("모의시험입니다. 배관·수전·센서 모형 숫자는 가정이고, 실물 벤치와 실주택 시험은 하지 않았습니다(대기).\n");
  printf("펌웨어와 같은 코드: core.h SigDetector(파형 찾기), snip.h(3초 조각 자르기·특징값).\n");

  printf("\n== 1) 조각 한 개 보기 (3.0bar, 잡음 8mbar) ==\n");
  {
    Env e; e.seed = 7; Bench B(e);
    for (int ti = 0; ti < 5; ti++) for (int sp = 0; sp < 2; sp++) {
      auto ev = B.run(ti, sp == 0);
      for (auto& x : ev) {
        printf("   %-16s %s %s: 압력변화 %+.3fbar · 10→90%% %4dms · 최대기울기 %5.2fbar/초 · 넘침 %.3f · 흔들림 %.3fbar 주기 %3dms · 안정 %4dms · 유량 %.1f→%.1fL/분(90%% %dms)\n",
               TAPS[ti].name, sp == 0 ? "세게" : "천천히", x.open ? "열림" : "닫힘", x.f.dp, x.f.t1090, x.f.slope, x.f.over, x.f.osc, x.f.oscMs, x.f.settleMs,
               x.fl.q0, x.fl.q1, x.fl.tq90);
      }
      if (ev.size() < 2) printf("   %-16s %s: 파형 %zu개만 잡힘\n", TAPS[ti].name, sp == 0 ? "세게" : "천천히", ev.size());
    }
  }

  struct Case { const char* name; double psReg, psTest, noise; };
  Case cs[] = {{"기본: 3.0bar 등록 · 3.0bar 맞히기 · 잡음 8mbar", 3.0, 3.0, 0.008},
               {"공급압 바꿈: 3.0bar 등록 · 2.0bar 맞히기", 3.0, 2.0, 0.008},
               {"잡음 조금 큼: 3.0bar · 잡음 12mbar", 3.0, 3.0, 0.012},
               {"잡음 큼: 3.0bar · 잡음 16mbar", 3.0, 3.0, 0.016},
               {"잡음 아주 큼: 3.0bar · 잡음 20mbar", 3.0, 3.0, 0.020}};
  int ci = 2;
  for (auto& c : cs) {
    printf("\n== %d) %s ==\n", ci++, c.name);
    printf("   등록: 수전마다 세게 5번·천천히 5번 / 맞히기: 수전마다 세게 5번·천천히 5번(새로 흉내, 매번 여는 시간·정도 다름)\n");
    Env er; er.ps = c.psReg; er.noise = c.noise; er.seed = 11; Bench BR(er);
    Env et; et.ps = c.psTest; et.noise = c.noise; et.seed = 29; Bench BT(et);
    std::vector<Ev> reg, test; int tr = 0, lr = 0, tt = 0, lt = 0;
    collect(BR, 5, reg, tr, lr); collect(BT, 5, test, tt, lt);
    printf("   파형 잡힘: 등록 %d/%d, 맞히기 %d/%d · 엉뚱한 때 잡힌 파형 %d개\n", tr - lr, tr, tt - lt, tt, BR.falseSig + BT.falseSig);
    std::vector<Ev> to, tc, ro, rc;
    for (auto& e : test) (e.open ? to : tc).push_back(e);
    Acc all = classify(reg, test);
    printAcc("열림+닫힘", all, true);
    printAcc("열림만", classify(reg, to), false);
    printAcc("닫힘만", classify(reg, tc), false);
  }

  printf("\n   잡음 결과 풀이: 잡음이 크면 SigDetector가 '변화 중'(50ms 변화가 4mbar 넘음)에서 빠져나오지 못해 파형을 내지 못함.\n");
  printf("   내장 ADC 1mV = 압력 약 4.4mbar(계산: 분압 1.47 × 12bar 센서 ÷ 4V). 벤치 첫날 상태의 pn(압력 잡음)부터 확인해야 함.\n");
  printf("\n== 7) 조각·특징 크기 (계산) ==\n");
  printf("   조각: 3,000개 × 2바이트 = 6,000바이트, base64로 약 8,000바이트(JSON 머리 포함 약 8.3KB)\n");
  printf("   특징값 기록: JSON 약 450바이트(1초 유량 8개 포함)\n");
  printf("   하루 열고 닫기 60번 가정: 특징만 약 27KB/일·10MB/년, 조각까지(특징 포함) 약 0.55MB/일·200MB/년\n");
  return 0;
}
