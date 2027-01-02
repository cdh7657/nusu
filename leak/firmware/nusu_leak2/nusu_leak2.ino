/*
  누수감지기 펌웨어 LK-2.2  (ESP32-S3, 보일러실 인입부 · 대원설비 기사 설치형)
  LK-2.3b8 + 보충 방식 (1/2 19:55 대표 "넣어", 모의만): 설치 항목 cfg mkMode 0 자동·1 수동·2 모름. 수동 집은 신호 없고 TS3 안 오르는 보일러 쪽 흐름을
           '수동 보충'(flows boiler:"manual")으로 기록·셈하고(최근 7일 3번 이상이면 heat_leak) 그 흐름을 가르는 잠금 시험을 안 함. 15분(mkManSec) 넘으면 heat_leak 알림만.
           모름은 자동처럼 동작하고 상태에 mkGuess(auto·manual·unsure)만 보고(스스로 바꾸지 않음)
  LK-2.3b8 + 보충수 보강 (1/2 대표 "하드웨어팀에 넘겨", 모의만): F2 흐름 동안(끝 10초 포함) TS3가 3℃ 넘게 오르면 온수로 보고 보충수로 안 셈.
           평소의 2배를 넘은 날은 '평소'에 안 넣음(천천히 늘어나는 난방배관 누수도 놓치지 않게, 14일 이어지면 새 평소). 1시간 기록에 mkN·mkL.
           알림은 예전처럼 heat_leak(알림만, 잠금 없음)
  LK-2.3b8 + 수격 기록 (12/27 대표 "추천대로 넘겨", 모의만): 수전 닫힘마다 2초 뒤 원본 4,000회/초 링에서 최고 압력을 잼(알림 없음).
           1시간 기록에 hmN(닫힘 횟수)·hmMax(최고 압력 bar)·hmOver(범위 넘음 횟수), 상태에 하루 값 hmDay·hmDayMax·hmDayOver·hmLost,
           닫힘 조각(ev)에 pk(최고)·pk0(바로 앞)·pkOver. 범위 넘음 = cfg hmOver(기본 11.8bar) 이상(센서 0~1.2MPa, ADC 맨 위).
           압력파가 잦아드는 속도는 새로 계산하지 않음(3초 조각 원자료와 b6 특징값만). 누수 판정·잠금은 그대로
  LK-2.3b8 (12/26 대표 결정 "추천대로 해", 모의만): 알림 두 가지만 보탬. 잠금 동작은 b7 그대로
           - relock_soon: 누수 잠금을 고객이 앱에서 연 뒤 2시간(overrideSec)이 끝나기 10분 전(cfg relockWarnSec) 미리 알림.
             2시간이 끝나면 예전처럼 다음 잠금 시험에서 누수가 남아 있으면 다시 잠금. 그 10분 동안 다시 '열기'를 눌러도 지금 동작은 바뀌지 않음
           - heat_off: 실내 온도 센서 없이 TS2·TS3로 '난방이 오래 꺼진 것 같아요'. TS2 5℃ 밑인데 물 안 쓸 때 TS3가 6℃ 넘게 오른 적(난방 점화)이
             8시간 없으면(cfg heatOffSec·heatOffT2·heatRise). 켠 뒤 점화를 한 번도 못 봤으면 안 냄(상태 heatSeen). 집 비움 중엔 안 냄
  LK-2.3b7 (12/23 복지 안부 확인 받침, 모의만): 판단·잠금은 그대로(core.h 안 바꿈). 서버가 '평소 물 사용 흐름'과 비교하도록 올리는 것만 보탬.
           - 1시간 기록(/hist)에 n(그 시간 장치가 돈 초)·u(흐름 시작 횟수)·f(첫 흐름 시작 시각)·t2Min·thMin
           - 흐름이 시작되면 /flows/{시작}에 on:true를 바로 올리고, 끝나면 같은 자리를 끝 기록으로 덮음(오래 흐름은 서버가 봄)
           - 상태에 lastOpen(마지막 수전 열림 파형 시각): 변기 샘처럼 저절로 생긴 흐름을 사람 사용에서 빼려면 lastUse 대신 이것
           - 오래(cfg useIdleSec, 기본 30분) 물을 안 쓰다 쓰기 시작하면 상태를 바로 올림 → 서버가 연락 흐름을 바로 멈춤
           - 와이파이가 끊긴 동안 1시간·흐름·시험 기록을 RAM에 모아 두고(1시간 48칸·나머지 32칸) 다시 붙으면 차례로 올림
             (껐다 켜면 모아 둔 것은 사라짐 → 상태의 pend·pendLost로 서버가 앎). 상태 주기 cfg stEvery(기본 600초)
  LK-2.3b6 (12/18 수전 패턴용 이벤트 조각, 모의만): 수전 열림·닫힘·계단형 파형마다 4,000회/초 링에서 3초 조각(앞 0.5초·뒤 2.5초,
           1,000회/초)을 자르고 snip.h 로 특징값(압력 변화·10→90% 시간·최대 기울기·넘침·물망치 흔들림 크기와 주기·안정 시간·
           앞뒤 유량)을 계산 → /leak/{코드}/ev/{시각_종류_ms} 에 특징값을 매번 올림. 3초 조각(wf)은 cfg snipAll=1(벤치판 기본)이면
           매번, 0이면 하루 wfSigDay개까지 표본만, 수전 등록 시간에는 매번. 패턴 대조는 서버 몫, 누수 판단·잠금은 이 값을 안 씀.
           상태에 압력 잡음 pn(10분 중 가장 조용한 1초의 4,000회/초 표준편차, mbar) — 벤치 첫날 잡음부터 확인용
  LK-2.3b (12/17 벤치 시험판, 브랜치 lk23-bench — 12/16 결정 반영. 모의시험만, 실물 벤치 전)
   - 밸브: 분리형 구동기 밸콘 AT12-3T + 볼밸브(cfg vType=1, 기본). 릴레이1(GPIO4) 하나만 씀, NC1 → 구동기 흰색.
           릴레이 꺼짐 = 열림, 켜짐 = 닫힘. 잠근 동안 릴레이를 계속 켜 둠(예전 판은 6초 뒤 꺼서 다시 열렸음).
           옛 일체형 3선식은 cfg vType=0 (예전 동작 그대로)
   - 잠금 원칙: 잠금 시험에서 누수로 판정돼도 다시 열고 알림(core.h autoProtect 기본 끔). 잠금 유지는 고객이 앱에서 고름.
           단 집 비움 중 누수는 잠근 채 둠(12/17). 잠긴 채 배관 3℃ 밑이면 알림만(cold_locked), 자동으로 열지 않음
   - 보일러 급수는 밸브 앞에서 분기(설치 전제). 유량센서 위치 cfg flowPos: 0 밸브 뒤, 1 밸브·보일러 분기 앞(보충수 감시 heat_leak)
   - 물 틀어둠: 켠 뒤 2분 흐름을 배워 그보다 늘어난 흐름만 봄. 센서가 못 보는 양이면 "틀어 둔 물 멈춤" 알림은 끔
   - 누수 위치 분석용 원자료(12/17): 알림에 의심 위치 loc(house_pipe·fixture·heating)와 압력 하락 속도 rate,
           시험 한 번마다 /tests, 흐름 한 번마다 /flows, 1초 기록은 잠금 전후·잠긴 동안도 남김(유량·배관 온도 포함)
   - 유량센서 YF-B1(펄스, GPIO7, 펄스 카운터). 펄스가 한 번 들어온 뒤부터 유량으로 물 사용을 판단하고,
           그 전(센서 안 꽂음)에는 예전처럼 압력 파형으로 판단 → 센서 없이 먼저 벤치를 해도 설정을 바꿀 필요 없음 (cfg flowSrc)
   - 물 안 쓸 때 압력 1초 기록 → /leak/{코드}/sec/{시작시각} 에 60초씩 묶어 올림 (cfg secLog, secBatch)
           잠금 시험 앞 10초·잠긴 동안·밸브가 움직인 뒤 1분도 남김
   - 핀: GPIO7은 유량 펄스 전용(밸브 끝 접점은 vFb=1이고 flowSrc가 펄스가 아닐 때만). 끝 접점을 안 쓰면 GPIO7·8 내부 풀업 안 검
  LK-2.3 (12/3 기초형: 유량계·슈퍼캡 없이 압력센서 + 전동볼밸브만. cfg noFlow=1 기본)
   - 유량계 없음: 수전 열림·닫힘 압력 파형으로 "물 쓰는 중"을 판단 → 조용한 10분 뒤 3분 압력시험
   - 슈퍼캡 없음: 시험 중 정전되면 밸브가 잠긴 채 멈춤 → 전기가 돌아오면 부팅 때 엶. 급하면 밸브 수동 손잡이
  LK-2.3 (12/3 시험기 부품 확정 반영)
   - 압력: 시험기는 ESP32-S3 내장 ADC(GPIO1)로 4,000회/초. ADS131M04는 국내 모듈이 없어 시험기에서 뺌(PRESS_ADC_INTERNAL 0이면 예전 코드)
           압력센서(1호기 보유분, 0.5~4.5V, 최대 압력은 cfg pmax) → 4.7kΩ/10kΩ 분압 → GPIO1
   - 밸브: 국내 11번가 DC12V 3선식 전동볼밸브 + 2채널 릴레이(하이 트리거). 릴레이1(GPIO4)=닫힘 선, 릴레이2(GPIO5)=열림 선에 12V,
           공통 선은 GND. 끝 접점 없음 → 시간 구동(vFb=0 기본, valveRunMs). 릴레이가 로우 트리거면 cfg vActLow=1
  LK-2.2 (12/1 확정 H·I·J② 반영)
   - 밸브: 12V 전동볼밸브 Tonhe A20 DN15(CR5-01). IN1 HIGH=닫힘, IN2 HIGH=열림. 끝 접점(열림 GPIO7·닫힘 GPIO8, 도달 시 LOW)까지 구동,
           10초 넘으면 멈추고 "밸브 고착" 알림, 끝 접점이 둘 다 떨어져 있으면 "중간 위치" 알림
   - 운용(J②): 평소 열림. 잠금은 ① 압력시험 3분(마지막 시험 1시간 뒤 + 유량 0이 10분일 때만) ② 집 비움 ③ 누수 잠금
           시험 중 수전 사용(압력 급락)이면 취소하고 바로 엶. 계속 흘러서 시험을 못 하면 "지속 흐름"(물 틀어 둠이면 뺌)
   - 정전(I, GPIO6 12V 분압 100k/22k): 시험·집 비움 잠금이면 슈퍼캡으로 열기, 누수 잠금·열림이면 그대로 → 기록 후 절전(깊은 잠)
  ------------------------------------------------------------
  배관 순서(12/1 확정): [메인밸브]→[스트레이너]→[초음파 유량계 DN15]→[12V 전동볼밸브]→[냉수 온도 T1]→[압력센서]→[보일러 분기]→ 집 안
            ※ 수동 볼밸브 바이패스(평소 잠금·손잡이 묶음)는 스트레이너 앞 → 압력센서 뒤
            ※ 보일러 분기가 장치 뒤라서 잠금 중엔 보일러 보충수도 끊김 → 수전 파형처럼 열림 판정으로 엶

  하는 일
   1) 압력 1,000회/초 → core.h SigDetector 가 수전 열림/닫힘/계단형(파손) 파형을 찾음
   2) 1초마다 유량(RS485 Modbus) + 압력 + 파형 → core.h Core 가 판정, 밸브 열기/잠그기
   3) 알림은 /leak/{코드}/alerts 에 기록 → 서버(functions)가 고객·관리자 폰으로 푸시
   4) 1시간마다 기록(사용량·최대 유량·최저 압력·잠금 시간) → 서버가 주 1회 보고서
   5) 고객앱 명령: 열기 / 쓰는 중이에요 / 집 비움 / 물 틀어둠 / 지금 점검 / 수전 등록
   6) 와이파이 설정은 v1과 같음(BOOT 5초 → DAEWON-LEAK-XXXX)
   7) LK-2.1: 배관 온도(DS18B20 냉수·온수) → 잠긴 동안 온도 보정, 동파 위험 신호(저온·틀어둔 물 멈춤·압력 상승, 알림만)
   8) LK-2.1: 플로우시스템 연구용 이벤트 파형 저장
        - 밸브 잠금/열림 순간: 4,000회/초 원시 압력 2초(앞 0.25초 + 뒤 1.75초) → 배관 반사파 자료
        - 수전 열림/닫힘·계단형 파형: 1,000회/초 3초(앞 0.5초 + 뒤 2.5초) → 수전 파형 자료
        → /leak/{코드}/wf/{시각_종류} 에 올림. 하루 개수 제한(cfg wfValveDay·wfSigDay), 0이면 끔

  상태: 문법 확인과 모의 시험(leak/sim2)만 함. 실제 부품으로 시험하지 않음.
        ADS131M04 레지스터 값, 유량계 Modbus 레지스터는 부품 받은 뒤 데이터시트로 확인할 것.

  배선 (ESP32-S3 DevKitC 기준, 핀은 아래 상수로 바꿀 수 있음)
   ADS131M04  SCLK 12, DIN(MOSI) 11, DOUT(MISO) 13, CS 10, DRDY 9, SYNC/RESET 14, CLKIN ← 8.192MHz 발진기
              AIN0P/N ← 압력센서 출력(분압해서 ±1.2V 안으로)
   RS485(MAX3485) RO→RX 18, DI←TX 17, DE/RE 16      유량계 A/B
   밸브 H브리지(DRV8871, VM=12V) IN1 4, IN2 5   ※ 12V 전동볼밸브 2선 극성반전형: 극성대로 3~5초 돌면 끝에서 밸브 속 스위치가 멈춤
              펌웨어는 설정 시간(cfg valveRunMs)만큼 전기를 준 뒤 끊음. 도는 동안 판정·통신은 멈추지 않음
              전류 제한은 DRV8871 ILIM 저항으로 하드웨어가 정함(I = 64 / R[kΩ] A)
   밸브 전류 측정(선택) 션트 증폭 출력 → cfg iPin (기본 -1 = 없음). 있으면 걸림(과전류)·끝 도달(전류 끊김)을 봄
   정전 감지  12V 입력 분압(예 47k/10k → ×5.7) → GPIO 6 (ADC)   정전 대비 방식은 하드웨어부 확정 전(cfg pwrFailOpen)
   LED 48(보드 RGB 대신 일반 LED 쓰면 바꿀 것)  버튼 0(BOOT)
   온도센서 DS18B20 ×2 (방수 프로브)  DQ → GPIO 15 (4.7kΩ 풀업 3.3V), 한 선에 둘 다 연결
              ① 냉수: 밸브 뒤 배관 표면 ② 온수: 온수기(온수통) 나가는 배관 표면 — 둘 다 배관에 밀착하고 보온재로 감쌈
              어느 쪽이 냉수인지는 설치 때 관리화면에서 확인(손으로 쥐어 온도가 오르는 쪽), 바뀌었으면 cfg tSwap=1
   라이브러리: OneWire, DallasTemperature (아두이노 라이브러리 관리자)
*/
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SPI.h>
#include "esp_timer.h"
#include <time.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "mbedtls/base64.h"
#include "esp_sleep.h"
#include "core.h"
#include "bench.h"
#include "snip.h"
#include "pend.h"   // (b7) 못 올린 기록 칸(Arduino 자동 선언 때문에 헤더에 둠)
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

#define FW_VER "LK-2.3b8"
static const char* DB_URL = "https://daewon-booking-default-rtdb.asia-southeast1.firebasedatabase.app";
static const char* APP_URL = "https://cdh7657.github.io/nusu/?go=leak&dev=";

// ---- 핀 ----
static const int PIN_SCLK = 12, PIN_MOSI = 11, PIN_MISO = 13, PIN_CS = 10, PIN_DRDY = 9, PIN_SYNC = 14;
static const int PIN_RX = 18, PIN_TX = 17, PIN_DE = 16;
static const int PIN_V1 = 4, PIN_V2 = 5, PIN_VIN = 6;   // V1=IN1(닫힘 방향), V2=IN2(열림 방향)
static const int PIN_FB_OPEN = 7, PIN_FB_CLOSED = 8;     // 밸브 끝 접점(내부 풀업, 도달 시 LOW) — vFb=1일 때만
static const int PIN_FLOW = 7;                           // 유량센서 YF-B1 펄스 (10k/20k 분압으로 5V → 3.3V). 끝 접점 열림과 같은 핀
static const int PIN_LED = 2, PIN_BTN = 0;
static const int PIN_TEMP = 15;                          // DS18B20 1-wire: TS1(냉수)·TS3(보일러 온수 출구)·TS2(가장 추운 배관)를 한 선에
static const int PIN_FLOW2 = 21;                         // (12/17) 보일러 급수관 유량센서 F2 펄스 (F1과 같은 10k/20k 분압). 빈 핀 21
// 핀 겹침 정리(12/16 벤치 준비 문서 5번):
//  - 5V 전원 감시는 GPIO2(LED)에 두지 않음. 붙인다면 GPIO10(ADC1, 내장 ADC 판에서는 비어 있음) — 이 판에는 코드 없음
//  - ADS1115(SDA 8·SCL 9)는 벤치에서 쓰지 않음. 쓸 때는 끝 접점(8)·ADS131 DRDY(9)를 안 쓰는 판에서만
//  - GPIO3은 부팅 설정 핀이라 쓰지 않음. GPIO6은 12V 감시(100k/22k)

// ---- 보정값 (서버 cfg 로 바꿀 수 있음) ----
static float P_GAIN = 0.0f;     // bar / ADC 코드  (설치 때 0bar·기준압 두 점으로 맞춤, 0이면 아래 기본식)
static float P_OFF = 0.0f;
static float P_MAX = 12.0f;     // 센서 최대 압력(bar) — 보유 센서 라벨 값으로 cfg pmax 설정
#define PRESS_ADC_INTERNAL 1      // 1: ESP32-S3 내장 ADC(시험기)  0: ADS131M04
static const int PIN_PRESS = 1;   // 내장 ADC 입력(ADC1_CH0). ADC2는 와이파이와 겹쳐서 쓰지 않음
static float P_DIV = 1.47f;       // 분압 4.7k(위)/10k(아래, 1호기 보유 저항) → 센서 전압 = ADC 전압 × 1.47
static float VIN_MIN = 10.0f;   // 12V 입력이 이 밑으로 떨어지면 정전으로 봄
static float VIN_DIV = 5.545f;  // 입력 분압비(100k/22k → 12V가 약 2.2V)
static uint8_t MB_ID = 1;       // 유량계 Modbus 주소
static uint16_t MB_REG = 0;     // 순간유량 레지스터 (제품마다 다름 — 데이터시트로 확인)
static uint8_t MB_FMT = 0;      // 0: float ABCD, 1: float CDAB, 2: int32 × MB_SCALE
static float MB_SCALE = 0.001f;
static float MB_UNIT = 1.0f / 60.0f * 1000.0f;  // 유량계 단위 → L/분 (m³/h → ×1000/60)
static uint32_t MB_BAUD = 9600;
// 전동볼밸브 (공급사 확정 전 설정값 — 서버 cfg 로 바꿈)
static uint16_t VALVE_TIMEOUT_MS = 10000; // 끝 접점이 이 안에 안 오면 "밸브 고착"
static uint16_t VALVE_RUN_MS = 6000;      // 끝 접점을 안 쓸 때(cfg vFb=0) 전기를 주는 시간: 정격 5초 + 여유
static uint16_t VALVE_SETTLE_MS = 1500;   // 다 돈 뒤 압력이 가라앉을 때까지 파형 무시
static uint16_t VALVE_MA = 500;           // 정격 전류(mA, 공개 사양). 기록용 — 전류 제한은 DRV8871 ILIM 62kΩ(약 1A)
static bool     V_FB = false;             // 끝 접점 사용 (국내 3선식 밸브는 끝 접점 없음 → 시간 구동)
static bool     V_ACT_LOW = false;        // 릴레이 모듈이 로우 트리거면 1
// 유량 출처: 0 = 유량계 없음(압력 파형으로 "물 쓰는 중" 판단), 1 = YF-B1 펄스(펄스가 들어오기 전엔 0처럼 동작, 기본), 2 = RS485 유량계
static uint8_t  FLOW_SRC = 1;
static uint8_t  V_TYPE = 1;               // 0 = 일체형 3선식(시간 구동 뒤 끔), 1 = 분리형 AT12-3T(잠근 동안 릴레이 유지, 기본)
static bool     SEC_ON = true;            // 물 안 쓸 때 압력 1초 기록
FlowPulse fp;                             // 펄스 → L/분 (bench.h)
FlowPulse fp2;                            // (12/17) F2 보일러 급수관
static bool F2_ON = true;                 // F2 꽂음(cfg f2). flowPos 2일 때만 판정에 씀
float q2Now = NAN;                        // F2 L/분(없으면 NAN)
SecLog secLog;                            // 1초 기록 묶음 (bench.h)
bool flowWave() { return FLOW_SRC == 0 || (FLOW_SRC == 1 && !fp.seen); }   // 압력 파형으로 물 사용을 판단하는 중인지
bool tapOn = false; uint32_t tapOnMs = 0, lastSigMs = 0;
static bool     V_SWAP = false;           // 실물 배선에서 열림·닫힘이 반대면 1
static bool T_SWAP = false;     // 온도센서 냉·온수가 바뀌었으면 1
static int WF_VALVE_DAY = 20, WF_SIG_DAY = 30;  // 하루 파형 저장 개수(0이면 끔)
static bool SNIP_ALL = true;   // (b6) 수전 조각을 매번 올림(벤치·설치 등록용). 실제품 평소는 0 → 특징값 + 하루 wfSigDay개 표본
static int EV_DAY = 400;
static uint32_t USE_IDLE_SEC = 1800;   // (b7) 이만큼 안 쓰다 쓰기 시작하면 상태를 바로 올림
static uint32_t ST_EVERY = 600;        // (b7) 상태(하트비트) 주기 초
static float HM_OVER = 11.8f;          // (b8 수격) 이 압력(bar) 넘으면 센서 범위 넘음으로 셈. MSO1412MP 0~1.2MPa, ADC 맨 위 근처
// (b8 수격) 수전 닫힘마다 2초 뒤 원본 링에서 최고 압력을 잼(알림 없음, 기록만). 하루 상한 없음
struct HmQ { uint32_t trigN; bool on; }; static HmQ hmQ[8];
static uint32_t hmDayN = 0, hmDayOver = 0, hmLost = 0; static float hmDayMax = NAN;       // (b6) 하루 특징값 기록 상한(잡음으로 파형이 마구 잡힐 때 통신 보호)
struct QSec { uint32_t ms; float q, q2; };   // (b6) 1초 유량 최근 16초 → 조각의 앞뒤 유량
QSec qSec[16]; uint32_t qSecN = 0;
Preferences nv;
WebServer web(80);
DNSServer dns;
Core core;
SigDetector sd;

String code, wSsid, wPass;
bool portal = false; uint32_t portalUntil = 0;

// ---------------- 압력 4,000회/초 (ADS131M04) → 판정은 4개 평균 1,000회/초 ----------------
#if !PRESS_ADC_INTERNAL
SPIClass spiAdc(FSPI);
#endif
volatile float pFast = 0;            // 최근 압력(bar)
volatile double pAcc = 0; volatile uint32_t pAccN = 0;
static const int SNIP = 300;         // 알림 때 올릴 파형: 최근 3초, 100Hz
float snip[SNIP]; volatile int snipI = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t adcTask = nullptr;
Sig sigQ[8]; volatile int sigN = 0;   // 압력 작업 → loop 로 넘기는 파형
volatile bool adcOk = false;
volatile float pnMin = 1e9f;          // (b6) 가장 조용한 1초의 4,000회/초 압력 표준편차(bar). 상태 보낼 때 비움
// 원시 압력 링버퍼: 4,000회/초 × 10초. 값 = bar × 2000 (0.5mbar 단위, ±16bar)
static const int RING = 40000;     // 10초 (전동볼밸브가 3~5초 돌기 때문에 늘림)
int16_t ring[RING]; volatile uint32_t ringN = 0;   // 지금까지 쓴 개수
static const int FS_RAW = 4000;

#if !PRESS_ADC_INTERNAL
uint16_t adcXfer16(uint16_t cmd) {  // 24비트 워드 6개 프레임: 첫 워드에 명령, 응답은 다음 프레임 첫 워드
  digitalWrite(PIN_CS, LOW);
  uint32_t w0 = spiAdc.transfer16(cmd); spiAdc.transfer(0);
  for (int i = 0; i < 5; i++) { spiAdc.transfer16(0); spiAdc.transfer(0); }
  digitalWrite(PIN_CS, HIGH);
  return (uint16_t)w0;
}
void adcWreg(uint8_t addr, uint16_t val) {  // WREG 1개: 011a aaaa a000 0000, 다음 워드에 값
  digitalWrite(PIN_CS, LOW);
  spiAdc.transfer16(0x6000 | ((uint16_t)addr << 7)); spiAdc.transfer(0);
  spiAdc.transfer16(val); spiAdc.transfer(0);
  for (int i = 0; i < 4; i++) { spiAdc.transfer16(0); spiAdc.transfer(0); }
  digitalWrite(PIN_CS, HIGH);
}
int32_t adcReadCh0() {
  digitalWrite(PIN_CS, LOW);
  spiAdc.transfer16(0); spiAdc.transfer(0);                       // 상태 워드
  uint32_t b2 = spiAdc.transfer(0), b1 = spiAdc.transfer(0), b0 = spiAdc.transfer(0);  // CH0
  for (int i = 0; i < 4; i++) { spiAdc.transfer16(0); spiAdc.transfer(0); }  // CH1~3, CRC
  digitalWrite(PIN_CS, HIGH);
  int32_t v = (int32_t)((b2 << 16) | (b1 << 8) | b0);
  if (v & 0x800000) v |= 0xFF000000;
  return v;
}
float codeToBar(int32_t c) {
  if (P_GAIN != 0) return c * P_GAIN + P_OFF;
  // 기본식: ±1.2V 풀스케일, 센서 0.5~4.5V를 1/4로 분압(0.125~1.125V) 가정
  float v = c / 8388608.0f * 1.2f * 4.0f;
  return (v - 0.5f) / 4.0f * P_MAX;
}

#endif

#if PRESS_ADC_INTERNAL
// 내장 ADC: 0.25ms 타이머가 압력 작업을 깨움 → 4,000회/초
float codeToBar(int32_t mv) {
  if (P_GAIN != 0) return mv * P_GAIN + P_OFF;
  float v = mv / 1000.0f * P_DIV;            // 센서 출력 전압
  return (v - 0.5f) / 4.0f * P_MAX;
}
esp_timer_handle_t adcTimer = nullptr;
void adcTick(void*) { if (adcTask) xTaskNotifyGive(adcTask); }
int32_t adcReadCh0() { return analogReadMilliVolts(PIN_PRESS); }
#else
void IRAM_ATTR onDrdy() { BaseType_t w = pdFALSE; if (adcTask) vTaskNotifyGiveFromISR(adcTask, &w); if (w) portYIELD_FROM_ISR(); }

#endif

void adcLoop(void*) {
  uint32_t n = 0; float dec = 0; int decN = 0; float a4 = 0; int n4 = 0;
  double ns1 = 0, ns2 = 0; int nsN = 0;   // (b6) 1초 동안 합·제곱합 → 잡음
  for (;;) {
    if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20))) { adcOk = false; continue; }
    int32_t c = adcReadCh0();
    float p4 = codeToBar(c);
    adcOk = true;
    float q = p4 * 2000.0f; if (q > 32767) q = 32767; if (q < -32768) q = -32768;
    ring[ringN % RING] = (int16_t)lrintf(q); ringN = ringN + 1;
    ns1 += p4; ns2 += (double)p4 * p4;
    if (++nsN == FS_RAW) { double m = ns1 / nsN; float sd1 = (float)sqrt(fmax(0.0, ns2 / nsN - m * m)); if (sd1 < pnMin) pnMin = sd1; ns1 = ns2 = 0; nsN = 0; }
    a4 += p4; if (++n4 < 4) continue;      // 4개 평균 → 1,000회/초
    float p = a4 / 4; a4 = 0; n4 = 0;
    portENTER_CRITICAL(&mux); pFast = p; pAcc += p; pAccN++; portEXIT_CRITICAL(&mux);
    sd.feed(millis(), p);           // 파형 찾기
    if (sd.nout) {                  // 찾은 파형을 loop 쪽 대기열로 옮김
      portENTER_CRITICAL(&mux);
      for (int i = 0; i < sd.nout && sigN < 8; i++) sigQ[sigN++] = sd.out[i];
      portEXIT_CRITICAL(&mux);
      sd.nout = 0;
    }
    dec += p; if (++decN == 10) { snip[snipI] = dec / 10; snipI = (snipI + 1) % SNIP; dec = 0; decN = 0; }
    n++;
  }
}

void adcBegin() {
#if PRESS_ADC_INTERNAL
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_PRESS, ADC_11db);   // 약 0~3.1V
  xTaskCreatePinnedToCore(adcLoop, "adc", 4096, nullptr, 5, &adcTask, 0);
  esp_timer_create_args_t ta = {}; ta.callback = adcTick; ta.name = "adc";
  esp_timer_create(&ta, &adcTimer);
  esp_timer_start_periodic(adcTimer, 250);        // 250µs = 4,000회/초
#else
  pinMode(PIN_CS, OUTPUT); digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_SYNC, OUTPUT); digitalWrite(PIN_SYNC, LOW); delay(2); digitalWrite(PIN_SYNC, HIGH); delay(5);  // 리셋
  spiAdc.begin(PIN_SCLK, PIN_MISO, PIN_MOSI, PIN_CS);
  spiAdc.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));
  // CLOCK(0x03): CH0만 켬, OSR 1024(→ 8.192MHz에서 4,000회/초), 고분해능 모드  ※ 데이터시트로 확인
  //   (LK-2.0은 OSR 4096·1,000회/초. 반사파 자료 때문에 올림. 잡음은 4개 평균으로 판정 쪽은 같게 유지)
  adcWreg(0x03, (0x1 << 8) | (3 << 2) | 0x2);
  // GAIN1(0x04): CH0 이득 1
  adcWreg(0x04, 0x0000);
  pinMode(PIN_DRDY, INPUT_PULLUP);
  xTaskCreatePinnedToCore(adcLoop, "adc", 4096, nullptr, 5, &adcTask, 0);
  attachInterrupt(digitalPinToInterrupt(PIN_DRDY), onDrdy, FALLING);
#endif
}

float takeP() {  // 1초 평균
  portENTER_CRITICAL(&mux); double a = pAcc; uint32_t n = pAccN; pAcc = 0; pAccN = 0; portEXIT_CRITICAL(&mux);
  return (n > 200 && adcOk) ? (float)(a / n) : -1;   // n은 1,000회/초 기준 개수
}

// ---------------- 유량계 (RS485 Modbus RTU, 기능코드 03) ----------------
HardwareSerial mb(1);
uint16_t crc16(const uint8_t* b, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) { c ^= b[i]; for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1; }
  return c;
}
float readFlow() {  // L/분, 실패 -1
  uint8_t q[8] = {MB_ID, 0x03, (uint8_t)(MB_REG >> 8), (uint8_t)MB_REG, 0, 2, 0, 0};
  uint16_t c = crc16(q, 6); q[6] = c & 0xFF; q[7] = c >> 8;
  while (mb.available()) mb.read();
  digitalWrite(PIN_DE, HIGH); mb.write(q, 8); mb.flush(); digitalWrite(PIN_DE, LOW);
  uint8_t r[9]; int n = 0; uint32_t st = millis();
  while (n < 9 && millis() - st < 120) { if (mb.available()) r[n++] = mb.read(); }
  if (n < 9 || r[0] != MB_ID || r[1] != 0x03 || r[2] != 4) return -1;
  if (crc16(r, 7) != (uint16_t)(r[7] | (r[8] << 8))) return -1;
  uint32_t u = MB_FMT == 1 ? ((uint32_t)r[5] << 24 | (uint32_t)r[6] << 16 | (uint32_t)r[3] << 8 | r[4])
                           : ((uint32_t)r[3] << 24 | (uint32_t)r[4] << 16 | (uint32_t)r[5] << 8 | r[6]);
  float v; if (MB_FMT == 2) v = (int32_t)u * MB_SCALE; else memcpy(&v, &u, 4);
  v *= MB_UNIT;
  return (v < 0 || v > 200 || isnan(v)) ? -1 : v;
}

// ---------------- 밸브 (12V 전동볼밸브, 2선 극성반전, 끝 접점) ----------------
// 열기/잠그기 명령은 바로 돌아오고, valveTick()이 끝 접점(또는 시간)을 보고 전기를 끊음 → 5초 동안 판정·통신을 막지 않음
bool valveIsOpen = true;          // 목표 위치(판정 기준). 도는 중에도 목표로 봄
bool vMoving = false; bool vDir = true; uint32_t vStart = 0, vDoneMs = 0, vLowSince = 0;
bool vChkClose = false; uint32_t vChkFrom = 0; uint8_t vChkN = 0;   // 잠금 확인(유량이 멎었나)
uint8_t vFault = 0;               // 0 정상, 1 잠근 뒤에도 흐름, 3 고착(10초 안에 끝 접점 안 옴), 4 중간 위치
uint32_t vRuns = 0, vLastMs = 0;  // 구동 횟수, 마지막 구동 시간(ms) — 수명·고착 전조 기록
uint32_t nowEpoch();
void capRequest(const char*, uint32_t, uint16_t, uint16_t, uint8_t, uint32_t, bool);
void sendAlert(uint8_t a, uint32_t t, float info, float rate = 0);
bool fbOpen() { return digitalRead(PIN_FB_OPEN) == LOW; }
bool fbClosed() { return digitalRead(PIN_FB_CLOSED) == LOW; }
void vOut(int pin, bool on) { digitalWrite(pin, (on != V_ACT_LOW) ? HIGH : LOW); }
void valveCoast() { vOut(PIN_V1, false); vOut(PIN_V2, false); }   // 릴레이 둘 다 끔 (AT12-3T면 = 열림 쪽)
// 지금 목표·움직임에 맞게 릴레이 출력 (bench.h valveLevels). AT12-3T는 잠근 동안 계속 켜 둠
void valveApply() { bool a, b; valveLevels(V_TYPE, V_SWAP, valveIsOpen, vMoving, a, b); vOut(PIN_V1, a); vOut(PIN_V2, b); }
void valveCmd(bool open) {
  if (vMoving && vDir == open) return;                 // 같은 방향으로 이미 도는 중
  if (vMoving && V_TYPE == 0) { valveCoast(); delay(100); }   // 3선식 반대 방향 전환: 잠깐 쉬었다가
  valveIsOpen = open; core.valveOpen = open; vChkClose = false;
  nv.putBool("vopen", open);
  if (V_FB && (open ? fbOpen() : fbClosed())) { vDoneMs = millis(); valveApply(); return; }   // 이미 그 자리
  // 반사파 자료: 앞 0.5초 + 구동 5초 + 1.5초, 2,000회/초 (링 10초 안)
  capRequest(open ? "valve_open" : "valve_close", ringN, FS_RAW / 2, FS_RAW * 13 / 2, 2, nowEpoch(), true);
  vMoving = true; vDir = open; vStart = millis(); vLowSince = 0; vRuns++;
  valveApply();
}
void valveTick(uint32_t ms);
void valveBlocking(bool open) { valveCmd(open); while (vMoving) { valveTick(millis()); delay(10); } }
void valveTick(uint32_t ms) {
  if (!vMoving) return;
  uint32_t el = ms - vStart; bool stop = false; uint8_t fault = 0;
  if (V_FB) {
    if (vDir ? fbOpen() : fbClosed()) { if (!vLowSince) vLowSince = ms; else if (ms - vLowSince >= 50) stop = true; }   // 50ms 떨림 거름
    else vLowSince = 0;
    if (!stop && el >= VALVE_TIMEOUT_MS) { stop = true; fault = (!fbOpen() && !fbClosed()) ? 4 : 3; }
  } else stop = el >= VALVE_RUN_MS;   // AT12-3T: 끝 접점 없음 → 다 돌았다고 보는 시간(사양 약 4초). 출력은 그대로 유지
  if (!stop) return;
  vMoving = false; valveApply(); vDoneMs = ms; vLastMs = el;   // 3선식은 여기서 끔, AT12-3T는 잠금 신호 유지
  Serial.printf("[밸브] %s %lu ms%s\n", vDir ? "열림" : "잠김", (unsigned long)el, fault ? " 고장" : "");
  if (fault) {
    vFault = fault; uint32_t t = nowEpoch(); if (t) sendAlert(AL_VALVE_FAULT, t, fault);
    return;
  }
  if (!vDir) { core.closeDone(pFast); vChkClose = true; vChkFrom = ms + VALVE_SETTLE_MS; vChkN = 0; }   // 다 잠긴 압력을 시험 기준으로
}
bool valveSettling(uint32_t ms) { return vMoving || (vDoneMs && ms - vDoneMs < VALVE_SETTLE_MS); }
// 잠근 뒤 1초마다: 유량이 5초 이어지면 밸브가 덜 잠긴 것(유량계가 밸브 앞이라 바로 보임) → 열고 알림
void valveCheckClosed(uint32_t ms, float q, uint32_t t) {
  if (core.c.flowPos == 1) { vChkClose = false; return; }   // 유량센서가 밸브 앞이면 잠근 뒤 흐름은 보일러 보충수일 수 있어 덜 잠김 판정 못 함
  if (!vChkClose || vMoving || valveIsOpen || (int32_t)(ms - vChkFrom) < 0) return;
  if (q >= core.c.qMin) { if (++vChkN >= 5) {
      vChkClose = false; vFault = 1;
      if (t) sendAlert(AL_VALVE_FAULT, t, 1);
      valveCmd(true); core.st = ST_OPEN; core.stSince = t; core.awayLock = false;   // 안 잠기는 밸브로 시험하면 결과가 틀림
  } } else if (ms - vChkFrom > 30000) vChkClose = false;      // 30초 동안 흐름 없음 = 잘 잠김
  else vChkN = 0;
}
// ---------------- 유량센서 YF-B1 (펄스 카운터) ----------------
pcnt_unit_handle_t pcU = nullptr, pcU2 = nullptr; bool pcOk = false, pcOk2 = false;
bool pcntOpen(int pin, pcnt_unit_handle_t* u) {
  pcnt_unit_config_t uc = {}; uc.low_limit = -1; uc.high_limit = 30000;   // 1초마다 비움 (최대 약 275펄스/초)
  if (pcnt_new_unit(&uc, u) != ESP_OK) { Serial.printf("유량 펄스 카운터 실패(%d)\n", pin); return false; }
  pcnt_glitch_filter_config_t fc = {}; fc.max_glitch_ns = 1000;           // 1µs 미만 잡음 거름
  pcnt_unit_set_glitch_filter(*u, &fc);
  pcnt_channel_handle_t ch = nullptr;
  pcnt_chan_config_t cc = {}; cc.edge_gpio_num = pin; cc.level_gpio_num = -1;
  if (pcnt_new_channel(*u, &cc, &ch) != ESP_OK) { Serial.printf("유량 펄스 채널 실패(%d)\n", pin); return false; }
  pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);   // 올라가는 쪽만 셈
  gpio_pullup_dis((gpio_num_t)pin); gpio_pulldown_dis((gpio_num_t)pin);   // 외부 10k/20k 분압 그대로 (20k가 GND로 끌어내림)
  pcnt_unit_enable(*u); pcnt_unit_clear_count(*u); pcnt_unit_start(*u);
  return true;
}
void flowBegin() {
  if (FLOW_SRC != 1) return;
  pcOk = pcntOpen(PIN_FLOW, &pcU);
  pcOk2 = pcntOpen(PIN_FLOW2, &pcU2);   // F2. 안 꽂혀 있으면 펄스 0(풀다운)
}
uint32_t pcntTake(pcnt_unit_handle_t u, bool ok) {   // 지난 호출 뒤 펄스 수
  if (!ok) return 0;
  int c = 0; pcnt_unit_get_count(u, &c); pcnt_unit_clear_count(u);
  return c > 0 ? (uint32_t)c : 0;
}
uint32_t flowTake() { return pcntTake(pcU, pcOk); }
uint32_t flowTake2() { return pcntTake(pcU2, pcOk2); }

float readVin() { uint32_t mv = 0; for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_VIN); return mv / 8.0f / 1000.0f * VIN_DIV; }

// ---------------- 배관 온도 (DS18B20 최대 3개, 한 선) ----------------
// 역할: 0 TS1(냉수, 온도 보정·동파) · 1 TS3 보일러 온수 출구(온도 보정, 12/17 온수 쪽 누수·난방 보충수 가름) · 2 TS2(가장 추운 배관, 동파만)
// 기사가 설치 때 상태 화면의 주소를 보고 cfg ts1·tsH·ts2(16자리)로 정함. 안 정하면 찾은 순서: 3개면 TS1·온수·TS2, 2개면 TS1·온수(tSwap으로 바꿈)
OneWire ow(PIN_TEMP);
DallasTemperature ds(&ow);
DeviceAddress tAddr[3]; int tCount = 0; int8_t tRole[3] = {-1, -1, -1};   // tRole[역할] = tAddr 칸
String TS_A[3];                                       // cfg 로 받은 역할별 주소(16자리, 빈칸이면 순서대로)
float tcNow = NAN, thNow = NAN, t2Now = NAN; uint32_t tReqMs = 0; bool tPending = false;
String addrHex(const DeviceAddress a) { char b[17]; for (int i = 0; i < 8; i++) sprintf(b + i * 2, "%02X", a[i]); b[16] = 0; return String(b); }
void tempRoles() {
  for (int r = 0; r < 3; r++) tRole[r] = -1;
  bool byAddr = false;
  for (int r = 0; r < 3; r++) if (TS_A[r].length() == 16) { byAddr = true; for (int i = 0; i < tCount; i++) if (addrHex(tAddr[i]).equalsIgnoreCase(TS_A[r])) tRole[r] = i; }
  if (byAddr) return;
  if (tCount >= 1) tRole[0] = 0;
  if (tCount >= 2) { tRole[1] = 1; if (T_SWAP) { tRole[0] = 1; tRole[1] = 0; } }
  if (tCount >= 3) tRole[2] = 2;
}
uint8_t tempFound() { uint8_t m = 0; for (int r = 0; r < 3; r++) if (tRole[r] >= 0) m |= (r == 0 ? 1 : r == 2 ? 2 : 4); return m; }   // Cfg tsNeed 비트: 1 TS1·2 TS2·4 온수
void tempBegin() {
  ds.begin(); ds.setResolution(12); ds.setWaitForConversion(false);
  tCount = 0;
  for (int i = 0; i < ds.getDeviceCount() && tCount < 3; i++) if (ds.getAddress(tAddr[tCount], i)) tCount++;
  tempRoles();
  Serial.printf("온도센서 %d개\n", tCount);
}
void tempTick(uint32_t ms) {   // 2초마다 변환 요청, 0.8초 뒤 읽기 (판정을 막지 않음)
  if (!tCount) return;
  if (!tPending && ms - tReqMs >= 2000) { ds.requestTemperatures(); tReqMs = ms; tPending = true; return; }
  if (tPending && ms - tReqMs >= 800) {
    tPending = false;
    float v[3] = {NAN, NAN, NAN};
    for (int i = 0; i < tCount; i++) { float x = ds.getTempC(tAddr[i]); v[i] = (x <= -100 || x >= 84.9f) ? NAN : x; }  // -127: 끊김, 85: 변환 전 값
    tcNow = tRole[0] >= 0 ? v[tRole[0]] : NAN; thNow = tRole[1] >= 0 ? v[tRole[1]] : NAN; t2Now = tRole[2] >= 0 ? v[tRole[2]] : NAN;
  }
}

// ---------------- 이벤트 파형 저장 (플로우시스템 연구용) ----------------
// (b6) 수전 파형은 매번 특징값을 계산해 /ev 에 올리고(수전 패턴 대조용), 3초 조각(wf)은 snipAll·등록 시간·하루 표본 수로 정함.
//      뒤쪽 샘플이 모이는 즉시 링에서 꺼내 두므로 통신이 몇 초 막혀도 링(10초)에 덮이지 않음.
// 저장 대기 칸 Cap 은 snip.h 에 있음(아두이노가 함수 머리를 파일 위로 올리기 때문)
Cap capQ[6];
int wfDay = -1, wfValveN = 0, wfSigN = 0, evN = 0; uint32_t capLost = 0;
void wfDayRoll(uint32_t t) {
  time_t tt = t; struct tm lt; localtime_r(&tt, &lt);
  if (lt.tm_yday != wfDay) { wfDay = lt.tm_yday; wfValveN = 0; wfSigN = 0; evN = 0; hmDayN = 0; hmDayOver = 0; hmDayMax = NAN; }
}
Cap* capSlot(const char* kind, uint32_t trigN, uint16_t pre, uint16_t post, uint8_t dec, uint32_t t) {
  for (auto& c : capQ) if (!c.on) {
    c = Cap(); c.on = true; c.trigN = trigN; c.pre = pre; c.post = post; c.dec = dec; strncpy(c.kind, kind, 13); c.kind[13] = 0;
    c.t = t; c.tc = tcNow; c.th = thNow; c.st = core.st; c.vBefore = valveIsOpen; c.reqMs = millis();
    return &c;
  }
  capLost++;
  return nullptr;
}
void capRequest(const char* kind, uint32_t trigN, uint16_t pre, uint16_t post, uint8_t dec, uint32_t t, bool isValve) {
  if (!t) return;
  wfDayRoll(t);
  if (isValve ? (wfValveN >= WF_VALVE_DAY) : (wfSigN >= WF_SIG_DAY)) return;
  if (capSlot(kind, trigN, pre, post, dec, t)) { if (isValve) wfValveN++; else wfSigN++; }
}
// 수전 파형 하나: 특징값은 매번(하루 evDay까지), 3초 조각은 snipAll·등록 시간이면 매번, 아니면 하루 wfSigDay개
void snipRequest(const Sig& s, uint32_t trigN, uint32_t t, bool learn, const String& name) {
  if (!t) return;
  wfDayRoll(t);
  if (evN >= EV_DAY) return;
  bool wf = SNIP_ALL || learn || wfSigN < WF_SIG_DAY;
  Cap* c = capSlot(s.type == SIG_OPEN ? "open" : s.type == SIG_CLOSE ? "close" : "step", trigN, SNIP_PRE * 4, (SNIP_N - SNIP_PRE) * 4, 4, t);
  if (!c) return;
  c->isSig = true; c->sendWf = wf; c->evMs = s.tMs; c->mag = s.mag; c->dur = s.durMs;
  if (learn) { strncpy(c->name, name.c_str(), 23); c->name[23] = 0; }
  evN++; if (wf && !SNIP_ALL && !learn) wfSigN++;
}
const char* stName(uint8_t s);
int db(const char* method, const String& path, const String& body = "", String* out = nullptr);
String num(float v, int d = 2);
extern String code;
String jsonEsc(const char* s) { String o; for (; *s; s++) { if (*s == '"' || *s == '\\') o += '\\'; if ((uint8_t)*s >= 0x20) o += *s; } return o; }
// 3초 조각(또는 밸브 파형) 올리기. feat 가 있으면 특징값도 같이 넣음
void sendWfRec(const Cap& c, uint32_t t, const String& feat) {
  size_t olen = 0; mbedtls_base64_encode(nullptr, 0, &olen, (const uint8_t*)c.buf, c.n * 2);
  char* b64 = (char*)malloc(olen + 1);
  if (b64 && mbedtls_base64_encode((uint8_t*)b64, olen + 1, &olen, (const uint8_t*)c.buf, c.n * 2) == 0) {
    b64[olen] = 0;
    String b = String("{\"t\":") + t + ",\"kind\":\"" + c.kind + "\",\"fs\":" + (FS_RAW / c.dec) + ",\"pre\":" + (c.pre / c.dec) +
               ",\"n\":" + c.n + ",\"scale\":0.0005,\"tc\":" + num(c.tc, 2) + ",\"th\":" + num(c.th, 2) + ",\"st\":\"" + stName(c.st) +
               "\",\"valveBefore\":\"" + (c.vBefore ? "open" : "closed") + "\",\"fw\":\"" FW_VER "\"" + (feat.length() ? ",\"f\":" + feat : String("")) +
               ",\"d\":\"" + b64 + "\"}";
    int r = db("PUT", "/leak/" + code + "/wf/" + String(t) + "_" + c.kind, b, nullptr);
    Serial.printf("[파형] %s %d개 → %d\n", c.kind, c.n, r);
  }
  free(b64);
}
// 수전 조각의 특징값 JSON (업로드 형식 제안은 leak/sim4/업로드형식_제안.md)
String snipJson(const Cap& c, uint32_t tEv) {
  SnipFeat f = snipFeatures(c.buf, c.n, SNIP_PRE, SNIP_SCALE);
  int32_t rel[16]; float q[16], qb[16]; int k = 0; String qs = "[";
  uint32_t from = qSecN > 16 ? qSecN - 16 : 0;
  for (uint32_t i = from; i < qSecN; i++) {
    const QSec& e = qSec[i % 16]; int32_t r = (int32_t)(e.ms - c.evMs);
    if (r < -2500 || r > 6000) continue;
    rel[k] = r; q[k] = e.q; qb[k] = e.q2; k++;
    if (qs.length() > 1) qs += ",";
    qs += String("[") + r + "," + num(e.q, 2) + "," + num(e.q2, 2) + "]";
  }
  qs += "]";
  SnipFlow fl = snipFlow(rel, q, qb, k);
  String j = String("{\"t\":") + tEv + ",\"kind\":\"" + c.kind + "\",\"ms\":" + c.evMs + ",\"ok\":" + (f.ok ? "true" : "false") +
             ",\"p0\":" + num(f.p0, 3) + ",\"p1\":" + num(f.p1, 3) + ",\"dp\":" + num(f.dp, 3) + ",\"t1090\":" + f.t1090 +
             ",\"slope\":" + num(f.slope, 2) + ",\"over\":" + num(f.over, 3) + ",\"osc\":" + num(f.osc, 3) + ",\"oscMs\":" + f.oscMs +
             ",\"settle\":" + f.settleMs + ",\"noise\":" + num(f.noise * 1000, 1) + ",\"mag\":" + num(c.mag, 3) + ",\"dur\":" + c.dur +
             ",\"q0\":" + num(fl.q0, 2) + ",\"q1\":" + num(fl.q1, 2) + ",\"tq90\":" + fl.tq90 + ",\"b0\":" + num(fl.b0, 2) + ",\"b1\":" + num(fl.b1, 2) +
             ",\"qs\":" + qs + ",\"valve\":\"" + (c.vBefore ? "open" : "closed") + "\",\"st\":\"" + stName(c.st) + "\",\"tc\":" + num(c.tc, 1) +
             ",\"th\":" + num(c.th, 1) + ",\"wf\":" + (c.sendWf ? "true" : "false") + (c.name[0] ? ",\"name\":\"" + jsonEsc(c.name) + "\"" : String("")) +
             (isnan(c.pk) ? String("") : String(",\"pk\":") + num(c.pk, 2) + ",\"pk0\":" + num(c.pk0, 2) + ",\"pkOver\":" + (c.pkOver ? "true" : "false")) +   // (b8 수격)
             ",\"fw\":\"" FW_VER "\"}";
  return j;
}
void capService() {
  // 1) 뒤쪽 샘플이 다 모인 것은 바로 링에서 꺼내 둠
  for (auto& c : capQ) {
    if (!c.on || c.buf) continue;
    uint32_t startN = c.trigN >= c.pre ? c.trigN - c.pre : 0;
    int n = (c.pre + c.post) / c.dec;
    if (ringN < startN + (uint32_t)n * c.dec) continue;
    c.buf = (int16_t*)malloc(n * 2);
    if (!c.buf || !snipCut(ring, RING, ringN, startN, n, c.dec, c.buf)) {   // 메모리 없음 또는 이미 덮어씀(통신이 오래 막힘)
      free(c.buf); c.buf = nullptr; c.on = false; capLost++; continue;
    }
    c.n = n;
    if (!strcmp(c.kind, "close")) {   // (b8 수격) 닫힘 조각에 원본 최고 압력을 붙임
      int16_t pk; uint32_t at;
      if (snipPeak(ring, RING, ringN, c.trigN > FS_RAW / 10 ? c.trigN - FS_RAW / 10 : 0, FS_RAW * 21 / 10 < c.post ? FS_RAW * 21 / 10 : c.post, pk, at)) {
        c.pk = pk / 2000.0f; c.pkOver = c.pk >= HM_OVER;
        c.pk0 = snipMean(ring, RING, ringN, c.trigN > FS_RAW / 2 ? c.trigN - FS_RAW / 2 : 0, FS_RAW * 4 / 10, 0.0005f);
      }
    }
  }
  // 2) 꺼내 둔 것 하나를 올림. 수전 조각은 파형 뒤 5.6초의 1초 유량까지 기다렸다가 특징값과 함께
  for (auto& c : capQ) {
    if (!c.on || !c.buf) continue;
    if (c.isSig && (int32_t)(millis() - (c.evMs + 5600)) < 0) continue;
    if (c.isSig) {
      uint32_t lag = c.reqMs - c.evMs; uint32_t tEv = c.t - lag / 1000;   // 파형 시작 시각(초)
      String f = snipJson(c, tEv);
      char key[40]; snprintf(key, sizeof(key), "%lu_%s_%03lu", (unsigned long)tEv, c.kind, (unsigned long)(c.evMs % 1000));
      int r = db("PUT", "/leak/" + code + "/ev/" + key, f, nullptr);
      Serial.printf("[조각] %s 특징 → %d\n", c.kind, r);
      if (c.sendWf) sendWfRec(c, tEv, f);
    } else sendWfRec(c, c.t, "");
    free(c.buf); c.buf = nullptr; c.on = false;
    return;
  }
}

void hmCount(float b);
// (b8 수격) 닫힘 2초 뒤: 원본 4,000회/초에서 최고 압력 → 1시간·하루 횟수·최고값·범위 넘음
void hmService() {
  for (auto& h : hmQ) {
    if (!h.on || ringN < h.trigN + FS_RAW * 2) continue;
    h.on = false;
    int16_t pk; uint32_t at;
    if (!snipPeak(ring, RING, ringN, h.trigN > FS_RAW / 10 ? h.trigN - FS_RAW / 10 : 0, FS_RAW * 21 / 10, pk, at)) { hmLost++; continue; }
    float b = pk / 2000.0f;
    hmCount(b);
  }
}

// ---------------- 공통 ----------------
uint32_t nowEpoch() { time_t t = time(nullptr); return t > 1700000000 ? (uint32_t)t : 0; }
String makeCode() { const char* A = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"; String c; for (int i = 0; i < 10; i++) c += A[esp_random() % 32]; return c; }
String prettyCode() { return code.substring(0, 5) + "-" + code.substring(5); }
void led(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }
String num(float v, int d) { return isnan(v) ? String("null") : String(v, d); }

int db(const char* method, const String& path, const String& body, String* out) {
  if (WiFi.status() != WL_CONNECTED) return -1;
  WiFiClientSecure c; c.setInsecure();  // 시제품: 인증서 확인 생략 (양산 전 루트 인증서 넣기)
  HTTPClient h; h.setTimeout(8000);
  if (!h.begin(c, String(DB_URL) + path + ".json")) return -2;
  h.addHeader("Content-Type", "application/json");
  int r = (strcmp(method, "GET") == 0) ? h.GET() : h.sendRequest(method, body);
  if (out && r > 0) *out = h.getString();
  h.end(); return r;
}
double jnum(const String& js, const char* key, double def) {
  int i = js.indexOf(String("\"") + key + "\""); if (i < 0) return def;
  i = js.indexOf(':', i); if (i < 0) return def;
  String v = js.substring(i + 1); v.trim(); if (v.startsWith("null")) return def;
  if (v.startsWith("true")) return 1;
  if (v.startsWith("false")) return 0;
  return v.toDouble();
}
String jstr(const String& js, const char* key) {
  int i = js.indexOf(String("\"") + key + "\""); if (i < 0) return "";
  i = js.indexOf(':', i); int a = js.indexOf('"', i + 1); int b = js.indexOf('"', a + 1);
  return (a < 0 || b < 0) ? "" : js.substring(a + 1, b);
}

// ---------------- 상태·명령 ----------------
struct { bool away = false, trickle = false; float trickleLpm = 0; uint32_t openReq = 0, testReq = 0, ackReq = 0, closeReq = 0, learnUntil = 0; String learnName; } C;
uint32_t doneOpen = 0, doneTest = 0, doneAck = 0, doneClose = 0;
float qNow = 0, pNow = 0;

// 1시간 기록
struct Hour { uint32_t key = 0; float vol = 0, qMax = 0, pMin = 99, pMax = -1, qMinNight = 999, tcMin = 99, tcMax = -99, thMax = -99, thMin = 99, t2Min = 99; uint32_t closedSec = 0, n = 0, f = 0; uint16_t opens = 0, sigs = 0, u = 0, hmN = 0, hmOv = 0, mkN = 0; float hmMax = 0, mkL = 0; } H;
// (b8 수격) 닫힘 한 번의 최고 압력을 1시간·하루 기록에 셈
void hmCount(float b) {
  H.hmN++; if (b > H.hmMax) H.hmMax = b; if (b >= HM_OVER) H.hmOv++;
  hmDayN++; if (isnan(hmDayMax) || b > hmDayMax) hmDayMax = b; if (b >= HM_OVER) hmDayOver++;
}

// (b7) 와이파이가 끊겼을 때 못 올린 기록을 모아 두었다가 다시 올림. 같은 자리(경로)는 새 것만 남김
static Pend pendH[48], pendO[32]; static uint8_t pendHn = 0, pendOn = 0; static uint32_t pendLost = 0;
static void pendDrop(Pend* q, uint8_t& n, const String& path) {
  for (int i = 0; i < n; i++) if (path == q[i].path) { memmove(&q[i], &q[i + 1], sizeof(Pend) * (n - i - 1)); n--; i--; }
}
static void pendAdd(Pend* q, uint8_t& n, uint8_t cap, const String& path, const String& body) {
  if (path.length() >= sizeof(q[0].path) || body.length() >= sizeof(q[0].body)) { pendLost++; return; }
  if (n >= cap) { memmove(&q[0], &q[1], sizeof(Pend) * (cap - 1)); n = cap - 1; pendLost++; }   // 가장 오래된 것 버림
  strcpy(q[n].path, path.c_str()); strcpy(q[n].body, body.c_str()); n++;
}
// 1시간(hour=true)·흐름·시험 기록 올리기: 못 올리면 모아 둠
int dbKeep(const String& path, const String& body, bool hour) {
  Pend* q = hour ? pendH : pendO; uint8_t& n = hour ? pendHn : pendOn;
  pendDrop(q, n, path);
  int r = WiFi.status() == WL_CONNECTED ? db("PUT", path, body) : -1;
  if (r != 200) pendAdd(q, n, hour ? 48 : 32, path, body);
  return r;
}
// 다시 붙었을 때 한 번에 하나씩(오래된 것부터, 1시간 기록 먼저)
void pendFlush() {
  Pend* q = pendHn ? pendH : pendO; uint8_t& n = pendHn ? pendHn : pendOn;
  if (!n) return;
  if (db("PUT", q[0].path, q[0].body) == 200) { memmove(&q[0], &q[1], sizeof(Pend) * (n - 1)); n--; }
}

// 배운 온도 계수는 껐다 켜도 남게 저장
struct KSave { float k1, k2; int32_t kn; double aa, ab, bb, ap, bp; };
void kSave() { KSave k = {core.k1, core.k2, core.kn, core.sAA, core.sAB, core.sBB, core.sAP, core.sBP}; nv.putBytes("kl", &k, sizeof(k)); }
void kLoad() { KSave k; if (nv.getBytes("kl", &k, sizeof(k)) == sizeof(k)) { core.k1 = k.k1; core.k2 = k.k2; core.kn = k.kn; core.sAA = k.aa; core.sAB = k.ab; core.sBB = k.bb; core.sAP = k.ap; core.sBP = k.bp; } }

const char* stName(uint8_t s) { static const char* N[] = {"open", "hold", "closed_ok", "leak_held", "override"}; return s < 5 ? N[s] : "?"; }

void sendAlert(uint8_t a, uint32_t t, float info, float rate) {
  String s = "[";
  int i0 = snipI; for (int i = 0; i < SNIP; i++) { if (i) s += ","; s += String(snip[(i0 + i) % SNIP], 3); }
  s += "]";
  String b = String("{\"type\":\"") + ALERT_NAME[a] + "\",\"t\":" + t + ",\"p\":" + num(pNow) + ",\"q\":" + num(qNow) +
             ",\"st\":\"" + stName(core.st) + "\",\"valve\":\"" + (valveIsOpen ? "open" : "closed") + "\",\"info\":" + num(info, 3) +
             ",\"away\":" + (C.away ? "true" : "false") + ",\"tc\":" + num(tcNow, 1) + ",\"th\":" + num(thNow, 1) + ",\"t2\":" + num(t2Now, 1) + ",\"q2\":" + num(q2Now) +
             ((a == AL_PRESS_RISE || a == AL_TEMP_UNSURE) ? ",\"adm\":true" : "") +
             (alertLoc(a) ? String(",\"loc\":\"") + LOC_NAME[alertLoc(a)] + "\"" : String("")) +   // 누수 의심 위치(1차 규칙)
             (rate > 0 ? ",\"rate\":" + num(rate, 3) : String("")) + ",\"flowPos\":" + (int)core.c.flowPos + ",\"wave\":" + s + "}";
  int r = db("POST", "/leak/" + code + "/alerts", b);
  Serial.printf("[알림] %s → %d\n", ALERT_NAME[a], r);
}

// 3분 시험 결과 한 건: 시작·길이·잠근 압력·끝 압력·결과·잠긴 동안 보충수 초. 압력 곡선은 /sec 에 1초로 있음
void sendTest(uint32_t t, uint32_t t0, float p0, uint32_t heat, const Out& o) {
  static const char* R[] = {"cancel", "pass", "leak", "unsure", "boiler"};   // cancel: 수전 사용 등으로 취소, boiler: 압력이 보일러 압력 근처에서 멈춤(보충수)
  const char* res = (core.lastResT == t && core.lastRes <= 4) ? R[core.lastRes] : R[0];
  float dur = (float)(t - t0);
  String b = String("{\"t\":") + t0 + ",\"dur\":" + (uint32_t)dur + ",\"res\":\"" + res + "\",\"p0\":" + num(p0, 3) +
             ",\"p\":" + num(pNow, 3) + ",\"rate\":" + num(dur > 0 ? (p0 - pNow) / dur * 60.0f : 0, 4) +
             ",\"heatSec\":" + heat + ",\"flowPos\":" + (int)core.c.flowPos + ",\"tc\":" + num(tcNow, 1) + ",\"th\":" + num(thNow, 1) + ",\"t2\":" + num(t2Now, 1) +
             ",\"away\":" + (C.away ? "true" : "false") + ",\"next\":\"" + stName(core.st) + "\"}";
  dbKeep("/leak/" + code + "/tests/" + String(t0), b, false);
}

// 흐름 한 번(물 쓰기 한 번) 기록: 시작·길이·양·최대·수전 신호로 시작했는지. 변기 샘(일정 간격 소량)·보충수 패턴 분석용
struct { bool on = false; uint32_t t0 = 0, last = 0; float L = 0, peak = 0, L2 = 0; bool sig = false, closed = false; } FE;   // L2: 같은 동안 F2(보일러)로 간 양
void flowEpisode(uint32_t t) {
  if (flowWave()) { FE.on = false; return; }                     // 압력 파형 방식은 유량을 못 재므로 안 남김
  if (qNow >= core.c.qMin) {
    if (!FE.on) {
      FE.on = true; FE.t0 = t; FE.L = 0; FE.L2 = 0; FE.peak = 0; FE.sig = core.startHadSig; FE.closed = false;
      H.u++; if (!H.f) H.f = t;   // (b7) 그 시간 흐름 시작 횟수·첫 시작
      dbKeep("/leak/" + code + "/flows/" + String(t), String("{\"t\":") + t + ",\"on\":true,\"sig\":" + (FE.sig ? "true" : "false") + "}", false);   // (b7) 흐름 시작 바로
    }
    FE.L += qNow / 60.0f; if (!isnan(q2Now)) FE.L2 += q2Now / 60.0f; if (qNow > FE.peak) FE.peak = qNow; FE.last = t; if (!valveIsOpen) FE.closed = true;
  } else if (FE.on && t - FE.last >= 10) {
    FE.on = false;
    String b = String("{\"t\":") + FE.t0 + ",\"dur\":" + (FE.last - FE.t0 + 1) + ",\"L\":" + num(FE.L, 2) + ",\"peak\":" + num(FE.peak, 2) +
               ",\"sig\":" + (FE.sig ? "true" : "false") + ",\"closed\":" + (FE.closed ? "true" : "false") +
               (isnan(q2Now) ? String("") : String(",\"L2\":") + num(FE.L2, 2)) +
               (core.mkKindT && core.mkKindT + 15 >= t ? String(",\"boiler\":\"") + (core.mkKind == 1 ? "makeup" : core.mkKind == 3 ? "manual" : "hot") + "\"" : String("")) + "}";   // F2 판정(보충수/온수)   // closed: 밸브가 잠긴 동안 흐름(보충수)
    dbKeep("/leak/" + code + "/flows/" + String(FE.t0), b, false);   // 시작 기록을 끝 기록으로 덮음
  }
}

// 온도센서 목록: [{"a":주소,"r":역할(ts1·hot·ts2·없음),"c":온도}] → 기사가 손으로 데워 보며 역할을 정함
String tsList() {
  static const char* RN[3] = {"ts1", "ts3", "ts2"};   // ts3 = 보일러 온수 출구(cfg 키는 tsH 그대로)
  String s = "[";
  for (int i = 0; i < tCount; i++) {
    const char* r = ""; for (int k = 0; k < 3; k++) if (tRole[k] == i) r = RN[k];
    float x = ds.getTempC(tAddr[i]); if (x <= -100 || x >= 84.9f) x = NAN;
    if (i) s += ","; s += String("{\"a\":\"") + addrHex(tAddr[i]) + "\",\"r\":\"" + r + "\",\"c\":" + num(x, 1) + "}";
  }
  return s + "]";
}
void sendStatus(uint32_t t) {
  String b = String("{\"t\":") + t + ",\"p\":" + num(pNow) + ",\"q\":" + num(qNow) + ",\"st\":\"" + stName(core.st) +
             "\",\"valve\":\"" + (valveIsOpen ? "open" : "closed") + "\",\"lastTest\":" + core.lastTestPass +
             ",\"away\":" + (C.away ? "true" : "false") + ",\"trickle\":" + (C.trickle ? "true" : "false") +
             ",\"rssi\":" + WiFi.RSSI() + ",\"fw\":\"" FW_VER "\",\"kind\":\"v2\"" +
             ",\"tc\":" + num(tcNow, 1) + ",\"th\":" + num(thNow, 1) + ",\"tN\":" + tCount +
             ",\"autoLock\":" + (core.c.autoLock ? "true" : "false") + ",\"lastUse\":" + core.lastFlow + ",\"lastOpen\":" + core.lastOpenSig + ",\"heatSeen\":" + (core.heatOff.seen ? "true" : "false") + ",\"lastBurn\":" + core.heatOff.lastBurn + ",\"k1\":" + num(core.k1, 3) + ",\"k2\":" + num(core.k2, 3) + ",\"kn\":" + core.kn +
             ",\"vRuns\":" + vRuns + ",\"vFault\":" + vFault + ",\"vLastMs\":" + vLastMs +
             ",\"lock\":" + core.lockKind() + ",\"lastTestDone\":" + core.lastTestDone +
             ",\"vType\":" + V_TYPE + ",\"flow\":\"" + (flowWave() ? "wave" : FLOW_SRC == 2 ? "rs485" : "pulse") + "\",\"pulses\":" + fp.total +
             ",\"secLost\":" + secLog.lost + ",\"autoProtect\":" + (core.c.autoProtect ? "true" : "false") + ",\"flowPos\":" + (int)core.c.flowPos +
             ",\"t2\":" + num(t2Now, 1) + ",\"q2\":" + num(q2Now) + ",\"pulses2\":" + fp2.total + ",\"noAnsLock\":" + (int)core.c.noAnsLock +
             ",\"tsNeed\":" + (int)core.c.tsNeed + ",\"ts\":" + tsList() +
             ",\"pn\":" + num(pnMin < 1e8f ? pnMin * 1000 : NAN, 1) + ",\"evDay\":" + evN + ",\"capLost\":" + capLost + ",\"snipAll\":" + (SNIP_ALL ? "true" : "false") +
             ",\"hmDay\":" + hmDayN + ",\"hmDayMax\":" + num(hmDayMax, 2) + ",\"hmDayOver\":" + hmDayOver + ",\"hmLost\":" + hmLost +
             ",\"pend\":" + (pendHn + pendOn) + ",\"pendLost\":" + pendLost + ",\"stEvery\":" + ST_EVERY +
             ",\"mkDay\":" + core.mkDayN + ",\"mkDayL\":" + num(core.mkDayL, 2) + ",\"mkHidDay\":" + core.mkHidDay + ",\"mkDays\":" + core.mkHistCnt +
             ",\"mkMode\":" + (int)core.c.mkMode + ",\"mkAuto\":" + core.mkAutoN + ",\"mkFill\":" + core.mkFillN + ",\"mkGuess\":\"" + core.mkGuess(t) + "\"}";   // (b8 1/2) 보충 방식·짐작
  db("PUT", "/leak/" + code + "/st", b);
  pnMin = 1e9f;   // 다음 10분의 가장 조용한 1초를 새로 잼
  db("PUT", "/leakIndex/" + code + "/seen", String(t));
}

void sendHour() {
  if (!H.n) return;
  String b = String("{\"vol\":") + num(H.vol, 1) + ",\"qMax\":" + num(H.qMax, 1) + ",\"pMin\":" + num(H.pMin) + ",\"pMax\":" + num(H.pMax) +
             ",\"closed\":" + H.closedSec + ",\"opens\":" + H.opens + ",\"sigs\":" + H.sigs +
             (H.qMinNight < 999 ? String(",\"qNight\":") + num(H.qMinNight, 3) : String("")) +
             (H.tcMin < 99 ? String(",\"tcMin\":") + num(H.tcMin, 1) + ",\"tcMax\":" + num(H.tcMax, 1) : String("")) +
             (H.thMax > -99 ? String(",\"thMax\":") + num(H.thMax, 1) + ",\"thMin\":" + num(H.thMin, 1) : String("")) +
             (H.t2Min < 99 ? String(",\"t2Min\":") + num(H.t2Min, 1) : String("")) +
             ",\"n\":" + H.n + ",\"u\":" + H.u + (H.f ? String(",\"f\":") + H.f : String("")) +
             (H.mkN ? String(",\"mkN\":") + H.mkN + ",\"mkL\":" + num(H.mkL, 2) : String("")) +   // (b8 1/2) 그 시간 F2 보충수 횟수·양
             (H.hmN ? String(",\"hmN\":") + H.hmN + ",\"hmMax\":" + num(H.hmMax, 2) + ",\"hmOver\":" + H.hmOv : String("")) + "}";   // (b8) 수격: 닫힘 횟수·최고 압력·범위 넘음   // (b7) n: 그 시간 돈 초, u: 흐름 시작 횟수, f: 첫 흐름 시작
  dbKeep("/leak/" + code + "/hist/" + String(H.key), b, true);
}

// 1초 압력 묶음 올리기: { t: 시작 시각(초), n, dt: 1, valve, st, flow, pm: [mbar…] }  (압력 오류는 null)
void sendSec() {
  if (!secLog.n) return;
  String b; b.reserve(64 + secLog.n * 6);
  b = String("{\"t\":") + secLog.t0 + ",\"n\":" + secLog.n + ",\"dt\":1,\"valve\":\"" + (secLog.vOpen ? "open" : "closed") +
      "\",\"st\":\"" + stName(secLog.st) + "\",\"flow\":\"" + (flowWave() ? "wave" : FLOW_SRC == 2 ? "rs485" : "pulse") + "\",\"pm\":[";
  for (int i = 0; i < secLog.n; i++) { if (i) b += ","; if (secLog.v[i] == -32768) b += "null"; else b += (int)secLog.v[i]; }
  b += "]";
  if (secLog.anyQ()) { b += ",\"q\":["; for (int i = 0; i < secLog.n; i++) { if (i) b += ","; b += (int)secLog.q[i]; } b += "]"; }   // 유량 L/분×100 (흐른 초가 있을 때만)
  if (!isnan(secLog.tc0)) b += ",\"tc\":" + num(secLog.tc0, 1);
  if (!isnan(secLog.th0)) b += ",\"th\":" + num(secLog.th0, 1);
  if (!isnan(secLog.t20)) b += ",\"t2\":" + num(secLog.t20, 1);
  if (secLog.anyQ2()) { b += ",\"q2\":["; for (int i = 0; i < secLog.n; i++) { if (i) b += ","; b += (int)secLog.q2[i]; } b += "]"; }   // F2 L/분×100, -1 = 값 없음
  b += "}";
  int r = db("PUT", "/leak/" + code + "/sec/" + String(secLog.t0), b);
  if (r != 200) secLog.lost += secLog.n;            // 와이파이 끊김 등: 버리고 개수만 셈(상태에 보고)
  secLog.clear();
}

void pullCfg() {
  String js; if (db("GET", "/leak/" + code + "/cfg", "", &js) != 200 || js == "null") return;
  Cfg& c = core.c;
  c.qMin = jnum(js, "qMin", c.qMin);
  c.burstLpm = jnum(js, "burstLpm", c.burstLpm); c.burstSec = jnum(js, "burstSec", c.burstSec);
  c.unexplSec = jnum(js, "unexplSec", c.unexplSec);
  c.contDay = jnum(js, "contDay", c.contDay); c.contNight = jnum(js, "contNight", c.contNight);
  c.awayL = jnum(js, "awayL", c.awayL);
  c.idleCloseSec = jnum(js, "idleCloseSec", c.idleCloseSec);
  c.holdSec = jnum(js, "holdSec", c.holdSec); c.holdDrop = jnum(js, "holdDrop", c.holdDrop); c.useDrop = jnum(js, "useDrop", c.useDrop);
  c.nightFrom = jnum(js, "nightFrom", c.nightFrom); c.nightTo = jnum(js, "nightTo", c.nightTo);
  c.autoProtect = jnum(js, "autoProtect", c.autoProtect) != 0;
  c.burstAckSec = jnum(js, "burstAckSec", c.burstAckSec); c.bigLpm = jnum(js, "bigLpm", c.bigLpm);
  c.ackWaitDay = jnum(js, "ackWaitDay", c.ackWaitDay); c.ackWaitNight = jnum(js, "ackWaitNight", c.ackWaitNight);
  c.openThrOpen = jnum(js, "openThrOpen", c.openThrOpen); c.openThrClosed = jnum(js, "openThrClosed", c.openThrClosed);
  P_GAIN = jnum(js, "pGain", P_GAIN); P_OFF = jnum(js, "pOff", P_OFF); P_MAX = jnum(js, "pmax", P_MAX);
  MB_ID = jnum(js, "mbId", MB_ID); MB_REG = jnum(js, "mbReg", MB_REG); MB_FMT = jnum(js, "mbFmt", MB_FMT);
  MB_SCALE = jnum(js, "mbScale", MB_SCALE); MB_UNIT = jnum(js, "mbUnit", MB_UNIT);
  // LK-2.1
  c.kMax = jnum(js, "kMax", c.kMax); c.kMinWin = jnum(js, "kMinWin", c.kMinWin); c.tUnstable = jnum(js, "tUnstable", c.tUnstable);
  c.unsureMax = jnum(js, "unsureMax", c.unsureMax);
  c.coldC = jnum(js, "coldC", c.coldC); c.coldSec = jnum(js, "coldSec", c.coldSec);
  c.trickleStopFrac = jnum(js, "trickleStopFrac", c.trickleStopFrac); c.trickleStopSec = jnum(js, "trickleStopSec", c.trickleStopSec);
  c.riseFreeze = jnum(js, "riseFreeze", c.riseFreeze);
  T_SWAP = jnum(js, "tSwap", T_SWAP) != 0;
  WF_VALVE_DAY = jnum(js, "wfValveDay", WF_VALVE_DAY); WF_SIG_DAY = jnum(js, "wfSigDay", WF_SIG_DAY);
  SNIP_ALL = jnum(js, "snipAll", SNIP_ALL) != 0; EV_DAY = jnum(js, "evDay", EV_DAY);   // (b6)
  c.relockWarnSec = jnum(js, "relockWarnSec", c.relockWarnSec); c.heatOffSec = jnum(js, "heatOffSec", c.heatOffSec);   // (b8)
  c.heatOffT2 = jnum(js, "heatOffT2", c.heatOffT2); c.heatRise = jnum(js, "heatRise", c.heatRise);
  HM_OVER = jnum(js, "hmOver", HM_OVER);   // (b8 수격)
  c.mkTsRule = jnum(js, "mkTsRule", c.mkTsRule) != 0; c.mkThRise = jnum(js, "mkThRise", c.mkThRise);   // (b8 1/2 보충수)
  c.mkFreeze = jnum(js, "mkFreeze", c.mkFreeze) != 0; c.mkRelearn = jnum(js, "mkRelearn", c.mkRelearn);
  c.mkMode = jnum(js, "mkMode", c.mkMode); c.mkManSec = jnum(js, "mkManSec", c.mkManSec); c.mkManN7 = jnum(js, "mkManN7", c.mkManN7);   // (b8 1/2) 설치 항목 보충 방식 0 자동·1 수동·2 모름
  USE_IDLE_SEC = jnum(js, "useIdleSec", USE_IDLE_SEC); ST_EVERY = jnum(js, "stEvery", ST_EVERY); if (ST_EVERY < 60) ST_EVERY = 60;   // (b7)
  // 전동볼밸브 (공급사 확정값이 나오면 관리화면 cfg 로 넣음)
  VALVE_TIMEOUT_MS = jnum(js, "valveTimeoutMs", VALVE_TIMEOUT_MS); VALVE_RUN_MS = jnum(js, "valveRunMs", VALVE_RUN_MS);
  VALVE_SETTLE_MS = jnum(js, "valveSettleMs", VALVE_SETTLE_MS); VALVE_MA = jnum(js, "valveMa", VALVE_MA);
  V_FB = jnum(js, "vFb", V_FB) != 0 && FLOW_SRC != 1; V_SWAP = jnum(js, "vSwap", V_SWAP) != 0;   // GPIO7을 유량 펄스로 쓰면 끝 접점 못 씀
  {   // 유량 출처. 옛 키 noFlow(1 = 유량계 없음, 0 = RS485)도 받음. 바뀌면 저장하고 다시 켤 때 적용(펄스 카운터 설정 때문에)
    int fs = (int)jnum(js, "flowSrc", -1);
    if (fs < 0 && js.indexOf("\"noFlow\"") >= 0) fs = jnum(js, "noFlow", 1) != 0 ? 0 : 2;
    if (fs >= 0 && fs <= 2 && fs != nv.getUChar("flowSrc", FLOW_SRC)) { nv.putUChar("flowSrc", fs); Serial.printf("유량 출처 %d → 다시 켤 때 적용\n", fs); }
  }
  fp.ppl = jnum(js, "flowPpl", fp.ppl);
  { int fpos = (int)jnum(js, "flowPos", core.c.flowPos); if (fpos >= 0 && fpos <= 2 && fpos != core.c.flowPos) { core.c.flowPos = fpos; nv.putUChar("flowPos", fpos); } }
  // 12/17 저녁: 무응답 잠금(고객 선택, 저장 — 서버가 안 닿아도 켤 때 씀), F2, 보충수, TS2
  { int na = (int)jnum(js, "noAnsLock", core.c.noAnsLock); if (na >= 0 && na <= 3 && na != core.c.noAnsLock) { core.c.noAnsLock = na; nv.putUChar("noAnsLock", na); } }
  c.bigLeakLpm = jnum(js, "bigLeakLpm", c.bigLeakLpm); c.awayUseLock = jnum(js, "awayUseLock", c.awayUseLock) != 0;
  F2_ON = jnum(js, "f2", F2_ON) != 0; fp2.ppl = jnum(js, "flow2Ppl", fp2.ppl);
  c.mkMaxSec = jnum(js, "mkMaxSec", c.mkMaxSec); c.mkMaxL = jnum(js, "mkMaxL", c.mkMaxL); c.mkDiff = jnum(js, "mkDiff", c.mkDiff);
  c.mkLearnDays = jnum(js, "mkLearnDays", c.mkLearnDays); c.mkMinN = jnum(js, "mkMinN", c.mkMinN); c.mkAbsN = jnum(js, "mkAbsN", c.mkAbsN);
  c.mkMinL = jnum(js, "mkMinL", c.mkMinL); c.mkAbsL = jnum(js, "mkAbsL", c.mkAbsL); c.mkHidN = jnum(js, "mkHidN", c.mkHidN);
  c.hotSec = jnum(js, "hotSec", c.hotSec); c.hotFrac = jnum(js, "hotFrac", c.hotFrac); c.hotRise = jnum(js, "hotRise", c.hotRise); c.sigResetMax = jnum(js, "sigResetMax", c.sigResetMax); c.hotAbs = jnum(js, "hotAbs", c.hotAbs);
  c.leakFloor = jnum(js, "leakFloor", c.leakFloor); c.boilMaxP = jnum(js, "boilMaxP", c.boilMaxP); c.flatDrop = jnum(js, "flatDrop", c.flatDrop);
  { uint32_t fs = jnum(js, "flatSec", c.flatSec); if (fs >= 5 && fs <= 31) c.flatSec = fs; }   // 지켜보기 기록이 32초라서
  c.obsMaxSec = jnum(js, "obsMaxSec", c.obsMaxSec); c.tempFaultSec = jnum(js, "tempFaultSec", c.tempFaultSec);
  { int tn = (int)jnum(js, "tsNeed", -1); if (tn >= 0 && tn <= 7 && tn != core.c.tsNeed) { core.c.tsNeed = tn; nv.putUChar("tsNeed", tn); } }
  { static const char* K[3] = {"ts1", "tsH", "ts2"}; bool ch = false;
    for (int r = 0; r < 3; r++) { String a = jstr(js, K[r]); if (a.length() == 16 && a != TS_A[r]) { TS_A[r] = a; nv.putString(K[r], a); ch = true; } }
    if (ch) tempRoles(); }
  c.heatSec = jnum(js, "heatSec", c.heatSec); c.heatTests = jnum(js, "heatTests", c.heatTests); c.heatDayHits = jnum(js, "heatDayHits", c.heatDayHits); c.splitMaxLpm = jnum(js, "splitMaxLpm", c.splitMaxLpm);
  c.coldLockedSec = jnum(js, "coldLockedSec", c.coldLockedSec); c.trickleLearnSec = jnum(js, "trickleLearnSec", c.trickleLearnSec);
  c.fixMaxL = jnum(js, "fixMaxL", c.fixMaxL); c.fixMinSec = jnum(js, "fixMinSec", c.fixMinSec); c.fixMaxSec = jnum(js, "fixMaxSec", c.fixMaxSec);
  c.fixMaxGap = jnum(js, "fixMaxGap", c.fixMaxGap); c.fixN = jnum(js, "fixN", c.fixN); c.fixJit = jnum(js, "fixJit", c.fixJit);
  SEC_ON = jnum(js, "secLog", SEC_ON) != 0; secLog.batch = jnum(js, "secBatch", secLog.batch);
  { int vt = (int)jnum(js, "vType", V_TYPE); if (vt >= 0 && vt <= 1 && vt != V_TYPE) { V_TYPE = vt; nv.putUChar("vType", vt); valveApply(); } }
  { bool al = jnum(js, "vActLow", V_ACT_LOW) != 0; if (al != V_ACT_LOW) { V_ACT_LOW = al; nv.putBool("vActLow", al); valveApply(); } }
  VIN_MIN = jnum(js, "vinMin", VIN_MIN); VIN_DIV = jnum(js, "vinDiv", VIN_DIV);
  // 켜질 때 밸브를 움직이는 데 필요한 값은 저장(서버 연결 전에도 씀). 같으면 쓰지 않음
  if (nv.getBool("vSwap", false) != V_SWAP) nv.putBool("vSwap", V_SWAP);
  if (nv.getBool("vFb", false) != V_FB) nv.putBool("vFb", V_FB);
  if (nv.getFloat("vinMin", 10.0f) != VIN_MIN) nv.putFloat("vinMin", VIN_MIN);
  if (nv.getFloat("vinDiv", 5.545f) != VIN_DIV) nv.putFloat("vinDiv", VIN_DIV);
  // J② 시험 일정
  c.testEverySec = jnum(js, "testEverySec", c.testEverySec); c.testQuietSec = jnum(js, "testQuietSec", c.testQuietSec);
  c.qZero = jnum(js, "qZero", c.qZero); c.noTestSec = jnum(js, "noTestSec", c.noTestSec); c.fastDrop = jnum(js, "fastDrop", c.fastDrop);
  c.idleCloseAwaySec = jnum(js, "idleCloseAwaySec", c.idleCloseAwaySec);
  c.openCheckSec = jnum(js, "openCheckSec", c.openCheckSec);
  if (jnum(js, "kReset", 0) != 0 && core.kn) {  // 배관을 바꿨을 때 등: 관리화면에서 계수 다시 배우기
    core.k1 = core.k2 = 0; core.kn = 0; core.sAA = core.sAB = core.sBB = core.sAP = core.sBP = 0; kSave();
    db("PUT", "/leak/" + code + "/cfg/kReset", "0");
  }
}

// 명령: { open: 시각, close: 시각, test: 시각, ack: 시각, away: true/false, trickle: L/분(0=끔), autoLock: true/false, learn: {until, name} }
bool cmdFirst = true;
void pullCmd() {
  String js; if (db("GET", "/leak/" + code + "/cmd", "", &js) != 200 || js == "null") { cmdFirst = false; return; }
  C.openReq = jnum(js, "open", 0); C.testReq = jnum(js, "test", 0); C.ackReq = jnum(js, "ack", 0); C.closeReq = jnum(js, "close", 0);
  C.away = jnum(js, "away", 0) != 0;
  core.c.autoLock = jnum(js, "autoLock", core.c.autoLock) != 0;   // 고객앱 "이상 때 자동 잠금" (기본 끔)
  float tl = jnum(js, "trickle", 0); C.trickle = tl > 0; C.trickleLpm = tl;
  C.learnUntil = jnum(js, "until", 0); C.learnName = jstr(js, "name");
  if (cmdFirst) { cmdFirst = false; doneOpen = C.openReq; doneTest = C.testReq; doneAck = C.ackReq; doneClose = C.closeReq; }  // 켜기 전 명령은 무시
}

// 수전 등록: 등록 시간 동안 나온 파형과 5초 뒤 유량을 올림 → 서버/앱에서 이름 붙여 저장
struct PendFx { bool on = false; uint32_t t = 0; Sig s; } fx;
void sendFx(float q) {
  String b = String("{\"name\":\"") + C.learnName + "\",\"t\":" + fx.t + ",\"type\":" + fx.s.type + ",\"mag\":" + num(fx.s.mag, 3) +
             ",\"dur\":" + fx.s.durMs + ",\"q\":" + num(q, 2) + ",\"valve\":\"" + (valveIsOpen ? "open" : "closed") + "\"}";
  db("POST", "/leak/" + code + "/fx", b);
}

// ---------------- 와이파이 설정 화면 (v1과 같음) ----------------
const char PAGE_HEAD[] PROGMEM =
  "<!doctype html><html lang=ko><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
  "<title>누수감지기 설정</title><style>body{font:18px/1.5 sans-serif;margin:0;background:#f7f0e1;color:#33261a}"
  ".w{max-width:480px;margin:0 auto;padding:18px}h1{font-size:22px}.c{background:#fff;border-radius:14px;padding:16px;margin:12px 0}"
  "select,input,button{font:inherit;width:100%;padding:13px;margin:6px 0;border-radius:12px;border:1.5px solid #ccb98f;box-sizing:border-box}"
  "button{background:#33261a;color:#fff;font-weight:700;border:0}.code{font-size:30px;font-weight:900;letter-spacing:3px;text-align:center}"
  ".s{color:#7a6a58;font-size:15px}</style></head><body><div class=w>";

void pageRoot() {
  int n = WiFi.scanNetworks();
  String h = FPSTR(PAGE_HEAD);
  h += "<h1>대원 누수감지기 설정</h1><div class=c><div class=s>장치 코드</div><div class=code>" + prettyCode() + "</div>"
       "<div class=s>압력 <b id=p>" + num(pNow) + "</b> bar · 유량 <b id=q>" + num(qNow, 1) + "</b> L/분</div></div>"
       "<form class=c method=post action=/save><b>집 와이파이</b><select name=s>";
  for (int i = 0; i < n; i++) { String s = WiFi.SSID(i); if (!s.length()) continue; h += "<option" + String(s == wSsid ? " selected" : "") + ">" + s + "</option>"; }
  h += "</select><input name=m placeholder='목록에 없으면 직접 입력'><input name=k type=password placeholder='와이파이 비밀번호'>"
       "<button>저장하고 연결</button></form>"
       "<p class=s>저장하면 장치가 집 와이파이에 연결돼요. 그다음 고객앱 <b>집 → 누수감지기 연결</b>에서 위 코드를 넣어 주세요.</p>"
       "<script>setInterval(function(){fetch('/p').then(function(r){return r.json()}).then(function(j){p.textContent=j.p;q.textContent=j.q})},2000)</script>"
       "</div></body></html>";
  web.send(200, "text/html; charset=utf-8", h);
}
void pageSave() {
  String s = web.arg("m").length() ? web.arg("m") : web.arg("s"), k = web.arg("k");
  String h = FPSTR(PAGE_HEAD);
  WiFi.begin(s.c_str(), k.c_str());
  uint32_t st = millis(); while (WiFi.status() != WL_CONNECTED && millis() - st < 15000) delay(250);
  if (WiFi.status() == WL_CONNECTED) {
    nv.putString("ssid", s); nv.putString("pass", k); wSsid = s; wPass = k;
    h += "<h1>연결됐어요 ✅</h1><div class=c><div class=code>" + prettyCode() + "</div></div><div class=c style='word-break:break-all'>" +
         String(APP_URL) + code + "</div><p class=s>10초 뒤 설정용 와이파이가 꺼져요.</p></body></html>";
    web.send(200, "text/html; charset=utf-8", h); portalUntil = millis() + 10000;
  } else {
    WiFi.disconnect();
    h += "<h1>연결이 안 됐어요</h1><p>와이파이 이름과 비밀번호를 다시 확인해 주세요.</p><a href=/><button>다시 하기</button></a></div></body></html>";
    web.send(200, "text/html; charset=utf-8", h);
  }
}
void startPortal(uint32_t minutes) {
  portal = true; portalUntil = millis() + minutes * 60000UL;
  WiFi.mode(WIFI_AP_STA);
  String ap = "DAEWON-LEAK-" + code.substring(6);
  WiFi.softAP(ap.c_str()); dns.start(53, "*", WiFi.softAPIP());
  web.on("/", pageRoot); web.on("/save", HTTP_POST, pageSave);
  web.on("/p", []() { web.send(200, "application/json", "{\"p\":" + num(pNow) + ",\"q\":" + num(qNow, 1) + "}"); });
  web.onNotFound([]() { web.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/"); web.send(302); });
  web.begin();
}
void stopPortal() { web.stop(); dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); portal = false; }
bool joinWifi(uint32_t ms) {
  if (!wSsid.length()) return false;
  WiFi.mode(WIFI_STA); WiFi.begin(wSsid.c_str(), wPass.c_str());
  uint32_t st = millis(); while (WiFi.status() != WL_CONNECTED && millis() - st < ms) delay(250);
  return WiFi.status() == WL_CONNECTED;
}

// ---------------- 정전 (I, 12/1) ----------------
// 시험 잠금·집 비움 잠금이면 슈퍼캡 전기로 열기 / 누수 잠금이면 그대로 / 열려 있으면 그대로 → 기록 후 절전
// 슈퍼캡 사용 가능 약 7.9C, 밸브 최악 2.5C + 전자부 0.5C (하드웨어부 계산)
void sleepUntilPower() {
  valveCoast();
  esp_sleep_enable_timer_wakeup(10ULL * 1000000ULL);   // 10초마다 깨서 전기가 돌아왔는지 봄 (깊은 잠 수십 µA)
  esp_deep_sleep_start();
}
void onPowerFail() {
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);           // 통신부터 꺼서 슈퍼캡 전기를 밸브에 씀
  if (adcTask) vTaskSuspend(adcTask);
  uint8_t k = core.lockKind(); bool opened = false;
  if (vMoving) valveCoast(), vMoving = false;           // 도는 중이었으면 일단 멈춤
  if (k == 1 || k == 2) { valveBlocking(true); opened = true; }   // 시험·집 비움 잠금 → 열기
  // 기록: 다음에 켜질 때 서버로 올림
  uint32_t t = nowEpoch();
  nv.putUInt("pfT", t ? t : 1); nv.putUChar("pfK", k); nv.putBool("pfOpen", opened);
  nv.putBool("pfOk", !opened || fbOpen() || !V_FB); nv.putUInt("pfMs", vLastMs);
  nv.putBool("held", k == 3);
  Serial.printf("[정전] 잠금 종류 %d → %s, 절전\n", k, opened ? "열기" : "그대로");
  Serial.flush();
  sleepUntilPower();
}
void sendPowerLog() {   // 정전 기록이 남아 있으면 올리고 지움
  uint32_t pt = nv.getUInt("pfT", 0); if (!pt) return;
  static const char* K[] = {"open", "test", "away", "leak"};
  uint8_t k = nv.getUChar("pfK", 0); if (k > 3) k = 0;
  String b = String("{\"type\":\"power_fail\",\"t\":") + pt + ",\"back\":" + nowEpoch() + ",\"lock\":\"" + K[k] +
             "\",\"opened\":" + (nv.getBool("pfOpen", false) ? "true" : "false") + ",\"ok\":" + (nv.getBool("pfOk", true) ? "true" : "false") +
             ",\"ms\":" + nv.getUInt("pfMs", 0) + "}";
  if (db("POST", "/leak/" + code + "/log", b) > 0) nv.remove("pfT");
}

// ---------------- 시작 ----------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); led(false);
  pinMode(PIN_BTN, INPUT_PULLUP);
  // 저장값은 nv.begin 뒤에 읽어야 함 (예전 판은 begin 전에 읽어서 vActLow·noFlow 저장값이 켤 때 안 먹었음)
  nv.begin("leak2", false);
  V_ACT_LOW = nv.getBool("vActLow", V_ACT_LOW);
  FLOW_SRC = nv.getUChar("flowSrc", FLOW_SRC); if (FLOW_SRC > 2) FLOW_SRC = 1;
  V_TYPE = nv.getUChar("vType", V_TYPE); if (V_TYPE > 1) V_TYPE = 1;
  core.c.flowPos = nv.getUChar("flowPos", 2); if (core.c.flowPos > 2) core.c.flowPos = 2;   // 유량센서 위치(0 밸브 뒤, 1 밸브·보일러 분기 앞, 2 보일러 분기 밸브 뒤+F2, 12/17 기본)
  core.c.noAnsLock = nv.getUChar("noAnsLock", 0); if (core.c.noAnsLock > 3) core.c.noAnsLock = 0;   // 무응답 큰 누수 잠금(고객 선택). 0 안 고름 = 알림만
  { static const char* K[3] = {"ts1", "tsH", "ts2"}; for (int r = 0; r < 3; r++) TS_A[r] = nv.getString(K[r], ""); }
  valveCoast(); pinMode(PIN_V1, OUTPUT); pinMode(PIN_V2, OUTPUT); valveCoast();   // 출력 켜기 전에 꺼짐 값부터(로우 트리거 릴레이 보호). AT12-3T는 꺼짐 = 열림
  pinMode(PIN_DE, OUTPUT); digitalWrite(PIN_DE, LOW);
  analogReadResolution(12);

  VIN_MIN = nv.getFloat("vinMin", VIN_MIN); VIN_DIV = nv.getFloat("vinDiv", VIN_DIV);
  V_SWAP = nv.getBool("vSwap", V_SWAP); V_FB = nv.getBool("vFb", V_FB) && FLOW_SRC != 1;
  if (V_FB) { pinMode(PIN_FB_OPEN, INPUT_PULLUP); pinMode(PIN_FB_CLOSED, INPUT_PULLUP); }   // 끝 접점을 쓸 때만 풀업(GPIO7은 유량 펄스와 같은 핀)
  // 정전 중 깨어남(절전 타이머): 아직 전기가 없으면 밸브는 건드리지 않고 다시 잠
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER && readVin() < VIN_MIN + 0.3f) sleepUntilPower();
  code = nv.getString("code", "");
  if (code.length() != 10) { code = makeCode(); nv.putString("code", code); }
  wSsid = nv.getString("ssid", ""); wPass = nv.getString("pass", "");
  Serial.printf("\n대원 누수감지기 %s  코드 %s\n", FW_VER, prettyCode().c_str());

  // 켜질 때: 누수로 잠가 둔 상태였으면 그대로, 아니면 연다 (전원 문제로 물이 끊기지 않게)
  //   누수 잠금(ST_LEAK_HELD): 고객 잠그기·자동 잠금·무응답 잠금·집 비움 누수, 12/17 21:13부터 잠금 시험 중 누수도
  //   → 껐다 켜져도 잠금 유지(고객이 앱에서 열 때까지). AT12-3T는 ESP32가 켜지기 전 몇 초 동안 릴레이가 꺼져 있어 잠깐 열렸다가 다시 잠김(벤치 확인)
  bool held = nv.getBool("held", false);
  if (held) { valveBlocking(false); core.st = ST_LEAK_HELD; core.valveOpen = false; }
  else valveBlocking(true);

  kLoad();
  if (FLOW_SRC == 2) mb.begin(MB_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  flowBegin();
  tempBegin();
  {   // 있어야 할 온도센서: 저장값(서버 cfg tsNeed)이 없으면 처음 켤 때 찾은 센서로 정하고 저장 → 나중에 빠지면 temp_fault
    uint8_t tn = nv.getUChar("tsNeed", 255);
    if (tn > 7) { tn = tempFound(); nv.putUChar("tsNeed", tn); }
    core.c.tsNeed = tn;
  }
  adcBegin();
  if (!joinWifi(20000)) startPortal(10);
  configTime(9 * 3600, 0, "pool.ntp.org", "time.google.com");
}

uint32_t lastSec = 0, lastStatus = 0, lastCmd = 0, lastCfg = 0, btnDown = 0, lastRetry = 0;
bool booted = false, pfArmed = false; uint32_t pfSince = 0, fbOdd = 0; uint8_t fbSent = 0;

void loop() {
  uint32_t ms = millis();

  // 정전: 예비 전원이 있으면 밸브를 열어 둠 (정전 중 물이 끊기지 않게). 누수로 잠근 상태면 그대로 둠
  //   예비 전원 방식은 하드웨어부 확정 전 — 없으면 cfg pwrFailOpen=0 (현 위치 유지, 수동 손잡이로 대응)
  // 정전: 12V 입력이 0.1초 이상 낮으면 (I 처리)
  //   12V가 한 번이라도 정상으로 보인 뒤에만 작동 (USB만 꽂은 시험대에서 바로 잠들지 않게)
  float vin = readVin();
  if (vin >= VIN_MIN + 0.3f) pfArmed = true;
  if (pfArmed && vin < VIN_MIN) { if (!pfSince) pfSince = ms; else if (ms - pfSince >= 100) onPowerFail(); }
  else pfSince = 0;

  if (digitalRead(PIN_BTN) == LOW) { if (!btnDown) btnDown = ms; else if (ms - btnDown > 5000 && !portal) { btnDown = 0; startPortal(15); } }
  else btnDown = 0;
  if (portal) {
    dns.processNextRequest(); web.handleClient(); led((ms / 150) % 2);
    if ((int32_t)(ms - portalUntil) > 0) { stopPortal(); if (!joinWifi(20000) && !wSsid.length()) startPortal(10); }
  }

  valveTick(ms);
  tempTick(ms);
  capService();
  hmService();   // (b8 수격)

  // 1초마다 판정
  if (ms - lastSec >= 1000) {
    lastSec = ms;
    uint32_t t = nowEpoch();
    uint32_t pulses = flowTake();
    float qp = fp.update(pulses);                      // 펄스 → L/분, 센서를 아직 못 봤으면 -2
    qNow = FLOW_SRC == 2 ? readFlow() : (FLOW_SRC == 1 && fp.seen ? qp : 0); pNow = takeP();
    { float qb = fp2.update(flowTake2());               // F2: 보일러 급수관. flowPos 2·펄스 방식·꽂음일 때만 값, 아니면 NAN
      q2Now = (core.c.flowPos == 2 && FLOW_SRC == 1 && F2_ON && pcOk2) ? (fp2.seen ? qb : 0.0f) : NAN; }
    // 파형 기준은 밸브 상태에 따라 다름 (잠기면 배관이 단단해져 같은 수전도 압력 변화가 큼)
    sd.openThr = sd.closeThr = valveIsOpen ? core.c.openThrOpen : core.c.openThrClosed;
    Sig sigs[8]; int ns;
    portENTER_CRITICAL(&mux); ns = sigN; memcpy(sigs, sigQ, sizeof(Sig) * ns); sigN = 0; uint32_t rn = ringN; portEXIT_CRITICAL(&mux);
    if (valveSettling(millis())) ns = 0;   // 밸브가 도는 동안·직후 압력 변화는 수전 파형이 아님
    // 수전 파형 조각: 파형 시작 0.5초 전부터 2.5초 뒤까지, 1,000회/초로 줄여서 + 특징값 (b6)
    for (int i = 0; i < ns; i++) {
      uint32_t back = (millis() - sigs[i].tMs) * (FS_RAW / 1000);
      if (back < rn) snipRequest(sigs[i], rn - back, t, C.learnUntil > t, C.learnName);
      if (back < rn && sigs[i].type == SIG_CLOSE) {   // (b8 수격) 닫힘은 조각 상한과 상관없이 모두 최고 압력을 잼
        bool put = false; for (auto& h : hmQ) if (!h.on) { h.on = true; h.trigN = rn - back; put = true; break; }
        if (!put) hmLost++;
      }
    }
    if (flowWave()) {   // 유량계 대신: 수전 열림 파형~닫힘 파형 사이와 파형 뒤 1분은 "쓰는 중"(1L/분), 나머지는 0
      uint32_t m = millis();
      for (int i = 0; i < ns; i++) {
        lastSigMs = m;
        if (sigs[i].type == SIG_OPEN) { tapOn = true; tapOnMs = m; }
        if (sigs[i].type == SIG_CLOSE) tapOn = false;
      }
      if (tapOn && m - tapOnMs > 30UL * 60 * 1000) tapOn = false;   // 닫힘 파형을 놓쳤을 때 30분 뒤 풀림
      qNow = (tapOn || (lastSigMs && m - lastSigMs < 60000)) ? 1.0f : 0.0f;
    }
    qSec[qSecN % 16] = {millis(), qNow, q2Now}; qSecN++;   // (b6) 조각 앞뒤 유량용
    if (t) {
      time_t tt = t; struct tm lt; localtime_r(&tt, &lt);
      Inputs in;
      in.t = t; in.hour = lt.tm_hour; in.q = qNow; in.p = pNow;
      in.away = C.away; in.trickle = C.trickle; in.trickleLpm = C.trickleLpm;
      in.tc = tcNow; in.th = thNow; in.t2 = t2Now; in.q2 = q2Now;
      in.cmdOpen = C.openReq && C.openReq != doneOpen; if (in.cmdOpen) doneOpen = C.openReq;
      in.cmdTest = C.testReq && C.testReq != doneTest; if (in.cmdTest) doneTest = C.testReq;
      in.ack = C.ackReq && C.ackReq != doneAck; if (in.ack) doneAck = C.ackReq;
      in.cmdClose = C.closeReq && C.closeReq != doneClose; if (in.cmdClose) doneClose = C.closeReq;
      uint8_t st0 = core.st;
      uint32_t hT0 = core.stSince; float hP0 = core.p0; uint32_t hHeat = core.heatOn;   // 시험 기록용(판정 전 값)
      core.c.flowReal = !flowWave();
      Out o = core.step(in, sigs, ns);
      if (o.act == ACT_CLOSE && valveIsOpen) valveCmd(false);
      if (o.act == ACT_OPEN && !valveIsOpen) { valveCmd(true); H.opens++; }
      valveCheckClosed(millis(), qNow, t);
      // 서 있는 밸브의 끝 접점 확인: 둘 다 떨어짐(중간 위치) 또는 목표와 반대(손잡이로 돌림)가 5초 이어지면 한 번 알림
      if (V_FB && !valveSettling(millis())) {
        bool o2 = fbOpen(), c2 = fbClosed();
        uint8_t odd = (!o2 && !c2) ? 4 : ((valveIsOpen ? c2 : o2) ? 5 : 0);
        if (odd) { if (!fbOdd) fbOdd = t; else if (t - fbOdd >= 5 && fbSent != odd) { fbSent = odd; vFault = odd; sendAlert(AL_VALVE_FAULT, t, odd); } }
        else { fbOdd = 0; fbSent = 0; }
      }
      if (core.st != st0) { nv.putBool("held", core.st == ST_LEAK_HELD); sendStatus(t); }
      for (int i = 0; i < o.na; i++) sendAlert(o.alerts[i], t, o.info, o.rate);
      if (st0 == ST_HOLD && core.st != ST_HOLD) sendTest(t, hT0, hP0, hHeat, o);   // 3분 시험 한 번의 결과(누수 위치 분석용 원자료)
      flowEpisode(t);

      // 수전 등록
      if (C.learnUntil > t) {
        for (int i = 0; i < ns; i++) if (sigs[i].type == SIG_OPEN && !fx.on) { fx.on = true; fx.t = t; fx.s = sigs[i]; }
        if (fx.on && t - fx.t >= 5) { sendFx(qNow); fx.on = false; }
      } else fx.on = false;

      // 1시간 기록 (키 = YYYYMMDDHH)
      uint32_t key = (lt.tm_year + 1900) * 1000000UL + (lt.tm_mon + 1) * 10000UL + lt.tm_mday * 100UL + lt.tm_hour;
      if (H.key && key != H.key) { sendHour(); H = Hour(); kSave(); }
      H.key = key; H.n++; H.sigs += ns;
      if (qNow > 0) { H.vol += qNow / 60.0f; if (qNow > H.qMax) H.qMax = qNow; }
      if (pNow >= 0) { if (pNow < H.pMin) H.pMin = pNow; if (pNow > H.pMax) H.pMax = pNow; }
      if (!valveIsOpen) H.closedSec++;
      if (!isnan(tcNow)) { if (tcNow < H.tcMin) H.tcMin = tcNow; if (tcNow > H.tcMax) H.tcMax = tcNow; }
      if (!isnan(thNow)) { if (thNow > H.thMax) H.thMax = thNow; if (thNow < H.thMin) H.thMin = thNow; }
      if (!isnan(t2Now) && t2Now < H.t2Min) H.t2Min = t2Now;   // (b7)
      { static uint32_t prevMkT = 0; if (core.mkKindT != prevMkT) { prevMkT = core.mkKindT; if (core.mkKind == 1 || core.mkKind == 3) { H.mkN++; H.mkL += core.mkLastL; } } }   // (b8 1/2)
      { static uint32_t prevUse = 0;   // (b7) 오래 안 쓰다 쓰기 시작 → 상태 바로(서버가 안부 연락을 바로 멈춤)
        if (core.lastFlow && core.lastFlow != prevUse) { bool wake = !prevUse || core.lastFlow - prevUse >= USE_IDLE_SEC; prevUse = core.lastFlow;
          if (wake && WiFi.status() == WL_CONNECTED) { sendStatus(t); lastStatus = millis(); } } }
      if (valveIsOpen && lt.tm_hour >= 2 && lt.tm_hour < 5 && qNow >= 0 && qNow < H.qMinNight) H.qMinNight = qNow;

      // 1초 기록: 물 안 쓸 때 + 밸브가 잠겨 있거나 움직이는 동안 + 움직인 뒤 1분(잠금 전후 압력 곡선, 잠긴 동안 보충수 흐름).
      //   묶음을 새로 시작하면 직전 10초를 앞에 붙임. 물을 쓰기 시작하거나 1초가 빠지거나 밸브가 바뀌면 묶음을 끊고 올림
      bool idle = qNow < core.c.qZero;
      bool logNow = SEC_ON && (idle || !valveIsOpen || vMoving || (vDoneMs && millis() - vDoneMs < 60000));
      if (secLog.needFlush(t, logNow, valveIsOpen)) sendSec();
      if (logNow) { secLog.add(t, pNow, qNow, valveIsOpen, core.st, tcNow, thNow, q2Now, t2Now); if (secLog.full()) sendSec(); }
      secLog.ring(t, pNow, qNow, q2Now);
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    uint32_t t = nowEpoch();
    if (t && !booted) { booted = true; pullCfg(); sendStatus(t); sendPowerLog(); lastStatus = lastCfg = ms; }
    if (t && ms - lastStatus >= ST_EVERY * 1000UL) { lastStatus = ms; sendStatus(t); }
    { static uint32_t lastPend = 0; if (t && ms - lastPend >= 2000UL) { lastPend = ms; pendFlush(); } }   // (b7) 못 올린 기록 다시
    if (ms - lastCfg >= 3600000UL) { lastCfg = ms; pullCfg(); }
    // 잠긴 동안·확인 질문 중엔 자주(5초), 평소엔 20초마다 명령 확인
    uint32_t every = (!valveIsOpen || core.askT || C.learnUntil > t) ? 5000UL : 20000UL;
    if (t && ms - lastCmd >= every) { lastCmd = ms; pullCmd(); }
    if (!portal) led(core.st == ST_LEAK_HELD ? ((ms / 300) % 2) : ((ms / 1000) % 10) == 0);
  } else if (!portal && ms - lastRetry > 60000UL) { lastRetry = ms; WiFi.reconnect(); }
}
