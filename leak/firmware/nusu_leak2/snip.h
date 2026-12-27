#pragma once
// ---------------- 수전 패턴용 이벤트 조각 (LK-2.3b6, 12/18) ----------------
// 수전이 열리고 닫히는 순간(SigDetector 의 열림·닫힘·계단형 파형)마다
//   4,000회/초 원시 링버퍼에서 앞 0.5초 + 뒤 2.5초를 4개 평균으로 줄여 1,000회/초 3,000개 조각을 자르고,
//   그 조각에서 특징값을 계산한다. 유량 특징은 1초 유량값(F1·F2)에서 낸다.
// 장치는 자르고 계산해서 올리기만 한다. 패턴 대조는 서버 몫이고, 누수 판단·잠금(core.h)은 이 값을 쓰지 않는다.
// 아두이노와 PC 모의시험(leak/sim4)이 같은 코드를 쓴다.
#include <math.h>
#include <stdint.h>

static const int SNIP_FS = 1000;     // 조각 샘플 수/초
static const int SNIP_PRE = 500;     // 파형 시작 전 0.5초
static const int SNIP_N = 3000;      // 3초
static const float SNIP_SCALE = 0.0005f;   // 링버퍼 값 1 = 0.5mbar

// 링버퍼(길이 ringLen, 지금까지 쓴 개수 ringN)에서 startN 부터 n개를 dec개씩 평균해 out 에 담는다.
// 이미 덮어쓴 구간이면 false.
static inline bool snipCut(const int16_t* ring, uint32_t ringLen, uint32_t ringN, uint32_t startN, int n, int dec, int16_t* out) {
  uint32_t endN = startN + (uint32_t)n * dec;
  if (ringN < endN) return false;
  if (ringN - startN > ringLen - 400) return false;
  for (int i = 0; i < n; i++) {
    int32_t a = 0;
    for (int k = 0; k < dec; k++) a += ring[(startN + (uint32_t)i * dec + k) % ringLen];
    out[i] = (int16_t)(a / dec);
  }
  return true;
}

// (b8 수격) 링의 원본(4,000회/초) [startN, startN+n) 에서 가장 높은 값과 그 자리. 아직 안 모였거나 덮어썼으면 false
//   3초 조각은 4개 평균이라 날카로운 수격 꼭대기가 깎이므로, 최고 압력은 반드시 원본에서 잼
static inline bool snipPeak(const int16_t* ring, uint32_t ringLen, uint32_t ringN, uint32_t startN, uint32_t n, int16_t& pk, uint32_t& at) {
  if (ringN < startN + n || ringN - startN > ringLen - 400) return false;
  pk = -32768; at = startN;
  for (uint32_t i = 0; i < n; i++) { int16_t v = ring[(startN + i) % ringLen]; if (v > pk) { pk = v; at = startN + i; } }
  return true;
}
// 링 원본 [startN, startN+n) 평균(bar). 덮어썼으면 NAN
static inline float snipMean(const int16_t* ring, uint32_t ringLen, uint32_t ringN, uint32_t startN, uint32_t n, float scale) {
  if (ringN < startN + n || ringN - startN > ringLen - 400 || !n) return NAN;
  double a = 0; for (uint32_t i = 0; i < n; i++) a += ring[(startN + i) % ringLen];
  return (float)(a / n * scale);
}

// 장치의 파형 저장 대기 칸 하나(밸브 파형·수전 조각 함께 씀). nusu_leak2.ino 가 씀
struct Cap {
  bool on = false; uint32_t trigN = 0; uint16_t pre = 0, post = 0; uint8_t dec = 1; char kind[14] = ""; uint32_t t = 0;
  float tc = NAN, th = NAN; uint8_t st = 0; bool vBefore = true;
  bool isSig = false, sendWf = true; uint32_t evMs = 0, reqMs = 0; float mag = 0; uint16_t dur = 0; char name[24] = "";
  int16_t* buf = nullptr; int n = 0;
  float pk = NAN, pk0 = NAN; bool pkOver = false;   // (b8) 닫힘 조각: 원본에서 잰 최고 압력·바로 앞 압력·센서 범위 넘음
};

struct SnipFeat {
  bool ok = false;
  float p0 = NAN;       // 바뀌기 전 압력(bar, 앞 0.05~0.45초 평균) = 그때 공급압. 2bar·3bar 차이를 서버가 맞춤
  float noise = NAN;    // 바뀌기 전 흔들림(bar, 표준편차) = 센서 잡음 크기
  float p1 = NAN;       // 바뀐 뒤 압력(bar, 뒤 2.0~2.5초 평균)
  float dp = NAN;       // p1 - p0 (열림은 음수, 닫힘은 양수)
  uint16_t t1090 = 0;   // 10%→90% 변화 시간(ms). 천천히 열면 길다
  float slope = NAN;    // 가장 빠른 변화(bar/초, 20ms 기울기의 크기)
  float over = NAN;     // 넘침(bar): 바뀐 쪽으로 p1 보다 더 간 크기(물망치 첫 봉우리)
  float osc = NAN;      // 물망치 흔들림 크기(bar, 90% 지점 뒤 1초 동안 봉우리~골)
  uint16_t oscMs = 0;   // 흔들림 주기(ms). 0 = 잡음보다 작아서 못 봄. 수전까지 배관 길이에 따라 달라질 것으로 봄(벤치 대기)
  uint16_t settleMs = 0;// 시작부터 p1 근처(|dp|의 10% 또는 5mbar 안)에 머물기 시작할 때까지(ms)
};

// d: 1,000회/초 조각(값 × scale = bar), n개, pre = 파형 시작 위치
static inline SnipFeat snipFeatures(const int16_t* d, int n, int pre, float scale) {
  SnipFeat f;
  if (n < pre + 2000 || pre < 450) return f;
  auto P = [&](int i) { return d[i] * scale; };
  double s = 0, s2 = 0; int m = 0;
  for (int i = pre - 450; i < pre - 50; i++) { double v = P(i); s += v; s2 += v * v; m++; }
  f.p0 = (float)(s / m);
  f.noise = (float)sqrt(fmax(0.0, s2 / m - (s / m) * (s / m)));
  int a1 = pre + 2000, b1 = n < pre + 2500 ? n : pre + 2500;
  s = 0; m = 0; for (int i = a1; i < b1; i++) { s += P(i); m++; }
  f.p1 = (float)(s / m);
  f.dp = f.p1 - f.p0;
  float mag = fabsf(f.dp), sg = f.dp < 0 ? -1.0f : 1.0f;
  // 20ms 이동평균으로 잡음을 줄인 값으로 시간 특징을 잰다
  static const int W = 20;
  auto A = [&](int i) { double t = 0; int c = 0; for (int k = i - W / 2; k < i + W / 2; k++) if (k >= 0 && k < n) { t += P(k); c++; } return (float)(t / c); };
  float sl = 0;
  for (int i = pre - 50; i + W < pre + 1500 && i + W < n; i += 2) { float g = fabsf(A(i + W) - A(i)) * (1000.0f / W); if (g > sl) sl = g; }
  f.slope = sl;
  int i10 = -1, i90 = -1;
  if (mag >= 3 * f.noise && mag >= 0.005f) {
    for (int i = pre - 50; i < pre + 2000; i++) {
      float x = (A(i) - f.p0) * sg;
      if (i10 < 0 && x >= 0.1f * mag) i10 = i;
      if (i10 >= 0 && x >= 0.9f * mag) { i90 = i; break; }
    }
  }
  if (i10 >= 0 && i90 >= i10) f.t1090 = (uint16_t)(i90 - i10);
  float ov = 0; for (int i = pre; i < n; i++) { float x = (A(i) - f.p1) * sg; if (x > ov) ov = x; }
  f.over = ov;
  // 물망치 흔들림: 90% 지점 뒤 1초 동안 p1 둘레의 봉우리~골과 0 지나는 간격
  int o0 = i90 >= 0 ? i90 : pre + 100, o1 = o0 + 1000 < n ? o0 + 1000 : n;
  float mx = -1e9f, mn = 1e9f;
  for (int i = o0; i < o1; i++) { float x = A(i) - f.p1; if (x > mx) mx = x; if (x < mn) mn = x; }
  f.osc = mx - mn;
  if (f.osc > 6 * f.noise / sqrtf((float)W) + 0.004f) {   // 20ms 평균 뒤 잡음보다 충분히 클 때만 주기를 잰다
    float hy = f.osc * 0.15f; int sgn = 0, first = -1, last = -1, cnt = 0;
    for (int i = o0; i < o1; i++) {
      float x = A(i) - f.p1; int ns = x > hy ? 1 : x < -hy ? -1 : 0;
      if (ns && ns != sgn) { if (sgn) { if (first < 0) first = i; last = i; cnt++; } sgn = ns; }
    }
    if (cnt >= 3) f.oscMs = (uint16_t)(2.0f * (last - first) / (cnt - 1));
  }
  float band = fmaxf(0.1f * mag, 0.005f); int st = pre;
  for (int i = pre; i < n; i++) if (fabsf(A(i) - f.p1) > band) st = i;
  f.settleMs = (uint16_t)(st - pre);
  f.ok = true;
  return f;
}

// 유량 특징: 1초 유량값(그 초 끝 시각 rel[] ms, 파형 시작 기준)으로
//   q0 = 파형 앞 유량, q1 = 2~5.5초 뒤 정상 유량, tq90 = 변화의 90%에 닿은 초의 끝(ms, 1초 단위라 거침, -1 = 못 봄)
struct SnipFlow { float q0 = NAN, q1 = NAN, b0 = NAN, b1 = NAN; int tq90 = -1; };
static inline SnipFlow snipFlow(const int32_t* rel, const float* q, const float* qb, int k) {
  SnipFlow r; double s0 = 0, s1 = 0, u0 = 0, u1 = 0; int n0 = 0, n1 = 0, m0 = 0, m1 = 0;
  for (int i = 0; i < k; i++) {
    if (rel[i] <= 0 && rel[i] > -2500) { s0 += q[i]; n0++; if (!isnan(qb[i])) { u0 += qb[i]; m0++; } }
    if (rel[i] >= 3000 && rel[i] <= 5600) { s1 += q[i]; n1++; if (!isnan(qb[i])) { u1 += qb[i]; m1++; } }
  }
  if (n0) r.q0 = (float)(s0 / n0);
  if (n1) r.q1 = (float)(s1 / n1);
  if (m0) r.b0 = (float)(u0 / m0);
  if (m1) r.b1 = (float)(u1 / m1);
  if (n0 && n1 && fabsf(r.q1 - r.q0) >= 0.3f) {
    float d = r.q1 - r.q0;
    for (int i = 0; i < k; i++) if (rel[i] > 0 && (q[i] - r.q0) / d >= 0.9f) { r.tq90 = rel[i]; break; }
  }
  return r;
}
