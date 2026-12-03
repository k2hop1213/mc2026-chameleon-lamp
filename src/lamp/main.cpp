/*
  기말 프로젝트 - 카멜레온 무드등 v3

  물건을 진열대 가운데 받침대에 올리고 측정하면 링이 그 물건 색으로 켜진다.
  평소에는 스탠드 모양 무드등. 팔은 초음파 앞의 손 거리를 따라 올라가고 내려간다.
  PC 프로그램(pc/index.html)과 UART 패킷으로 양방향 통신한다.  (include/protocol.h, docs/protocol.md)

  측정 순서
    1. SW1 짧게 (PC "측정 준비") : 진열대 멈춤, 팔이 측정 각도로, 조도센서가 8mm 내려온다
    2. 원뿔 차광통 · 차광 슬리브를 끼우고 물건을 받침대에 올린다
    3. SW1 짧게 (PC "측정")      : 색을 재서 무드등을 그 색으로. 여러 번 해도 된다
    4. 통 · 슬리브를 빼고 SW1 길게 (PC "복귀") : 조도센서가 링 높이로 올라가고 평소로
    보정 : 준비 상태에서 SW3 길게 1번째 = 빈 받침대(검정), 흰 종이를 올리고 2번째 = 흰색

  색을 아는 방법  (docs/카멜레온_무드등_원리.png)
    조도센서는 밝기만 안다 -> 링을 끔 / 빨강 / 초록 / 파랑 으로 바꿔 가며 잰다.
    주변광을 빼고, 검정(빈 받침대) ~ 흰색(흰 종이) 으로 0 ~ 1 로 맞춘 비율이 물건 색이다.

  부품과 역할
    NeoPixel 링     A4        측정할 때는 조명, 평소에는 무드등   (V+ 는 어댑터, 470µF 커패시터)
    조도센서        A3        링 가운데.  5V -> GL5528 -> A3 -> 10kΩ -> GND
    서보 1 SG90     A0        조도센서 높이 (평소 : 링과 같은 높이, 측정 : 8mm 아래)
    서보 2 SG90     D4        팔 각도 (손 따라가기, 측정할 때는 측정 각도)
    DHT22           D6        온도가 3℃ 넘게 바뀌면 "다시 보정" 알림, 40℃ 넘으면 밝기 절반
    초음파 HC-SR04  Trig A5, Echo D13   사람 감지, 손 거리로 팔 각도, 손이 아주 가까우면 진열대 정지
    TB6612FNG       PWMA D3, AIN1 D7, AIN2 D8, STBY -> 5V    진열대 모터 속도 · 브레이크
    릴레이          IN D9     진열대 모터 전원(VM) 켜고 끄기
    가변저항        A1        진열대 회전 속도 (PC 가 고정 속도를 주면 그 값)
    부저            A2        측정음 (색마다 음 높이), 경보음
    LED             D5 (PWM)  지금 색이 원색에 가까울수록 밝게.  경보(과열 · 안전 정지 · 재보정)는 깜빡임
    SW1  D10        짧게 : 측정 준비 / 측정     길게 : 복귀
    SW2  D11        모드  복사한 색 -> 저장한 색 돌려 보기 -> 숨쉬기
    SW3  D12        짧게 : 지금 색 저장 (4칸)    길게 : 보정 (준비 상태에서)

  타이머 (3개뿐이라 나눠 쓴다)
    Timer0 : millis(), micros(), LED PWM (D5 = OC0B, analogWrite)
    Timer1 : 서보 2개 펄스 20ms  (10차시 방식. 비교 일치 A 에서 서보 1 시작, B 에서 서보 1 끝 + 서보 2 시작, 다시 B 에서 끝)
    Timer2 : 모터 PWM (D3 = OC2B 하드웨어 출력, 7.8kHz)
             + 같은 타이머의 오버플로 인터럽트(초당 7812번)로 부저 핀을 뒤집어 소리를 낸다
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <EEPROM.h>
#include <avr/interrupt.h>

#include "protocol.h"

// ── 핀 ───────────────────────────────────────────
const int NEO_PIN = A4;
const int CDS_PIN = A3;
const int POT_PIN = A1;
const int TRIG_PIN = A5;
const int ECHO_PIN = 13;
const int DHT_PIN = 6;
const int AIN1_PIN = 7;
const int AIN2_PIN = 8;
const int RELAY_PIN = 9;
const int LED_PIN = 5; // Active Low, PWM
// 서보 1 A0 (PC0), 서보 2 D4 (PD4), 부저 A2 (PC2), 모터 PWMA D3 (PD3) 는 레지스터로 직접 다룬다
// SW1 ~ SW3 = D10 ~ D12 = PB2 ~ PB4 (PCINT)

// ── 설정 (테스트 후 고치는 값) ─────────────────────────
const int MEASURE_LEVEL = 200;   // 측정할 때 링 밝기
const int SETTLE_MS = 1000;      // 색을 바꾸고 읽기까지 (테스트 SW2 응답 시험으로 정한다. 테스트 코드와 같은 값)
const float EMPTY_TOTAL = 0.15;  // 보정값 합이 이보다 작으면 물체 없음
const float GRAY_SAT = 0.15;     // 세 값 차이가 이보다 작으면 무채색
const float SAT_BOOST = 0.6;     // 반사광은 연하므로 가장 작은 값을 이만큼 빼서 진하게

const int CDS_UP = 20;       // 서보 1 : 조도센서 끝이 링 면과 같은 높이 (기구에 맞춰)
const int CDS_DOWN = 160;    // 서보 1 : 조도센서 끝이 링 면 8mm 아래
const int ARM_MEASURE = 90;  // 서보 2 : 머리가 진열대 바로 위에 수평 (원뿔 통이 맞물리는 각도)
const int ARM_LOW = 100;     // 서보 2 : 손 따라가기 가장 낮은 각도
const int ARM_HIGH = 150;    // 서보 2 : 가장 높은 각도
const int ARM_STEP = 2;      // 20ms 마다 이만큼씩 움직인다 (초당 100°, 갑자기 튀지 않게)

const float RECAL_DELTA_C = 3.0; // 보정 때보다 이만큼 온도가 바뀌면 다시 보정 알림
const float OVERHEAT_C = 40.0;   // 이보다 뜨거우면 밝기 절반

const int PRESENCE_CM = 100;           // 이 안에 사람이 있으면 켜짐
const unsigned long ABSENT_MS = 30000; // 이 시간 동안 아무도 없으면 꺼짐
const int HAND_STOP_CM = 10;           // 손이 이만큼 가까우면 진열대 정지
const int HAND_CLEAR_CM = 15;          // 이보다 멀어진 뒤
const unsigned long CLEAR_MS = 1500;   // 이 시간이 지나면 다시 회전
const int FOLLOW_NEAR_CM = 10;         // 손이 이 거리면 팔 ARM_LOW
const int FOLLOW_FAR_CM = 35;          // 손이 이 거리면 팔 ARM_HIGH (더 멀면 마지막 각도 유지)

const byte MIN_DUTY = 90;                 // 이보다 낮으면 마찰 때문에 출발을 못 한다 (11차시)
const unsigned long RELAY_HOLD_MS = 3000; // 릴레이는 바뀐 뒤 3초 동안 다시 안 바꾼다 (12차시)
const unsigned long STATUS_MS = 1000;     // PC 로 상태를 보내는 간격

const int RING_COUNT = 16;
const int SLOT_COUNT = 4;

Adafruit_NeoPixel ring(RING_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);

// ══════════════════════════════════════════════════
//  UART 보내기                               (4 · 5차시)
// ══════════════════════════════════════════════════
void send_packet(byte cmd, const byte *data, byte len) {
  byte sum = cmd + len;
  Serial.write(PROTO_STX);
  Serial.write(cmd);
  Serial.write(len);
  for (byte i = 0; i < len; i++) {
    Serial.write(data[i]);
    sum += data[i];
  }
  Serial.write(sum);
  Serial.write(PROTO_ETX);
}

void send_ack(byte cmd) {
  send_packet(cmd | ACK_FLAG, NULL, 0);
}

void send_error(byte code) {
  send_packet(RSP_ERROR, &code, 1);
}

void send_event(byte code) {
  send_packet(RSP_EVENT, &code, 1);
}

// ══════════════════════════════════════════════════
//  스위치 : PCINT, 짧게 / 길게                     (2차시)
// ══════════════════════════════════════════════════
const unsigned long LONG_MS = 800;
const unsigned long BOUNCE_MS = 30;

volatile byte ev_short = 0; // bit0 SW1, bit1 SW2, bit2 SW3
volatile byte ev_long = 0;
volatile byte prev_pb = 0x1C;
volatile unsigned long press_at[3];

ISR(PCINT0_vect) {
  byte now = PINB & 0x1C;
  byte fell = prev_pb & ~now; // 방금 눌림
  byte rose = ~prev_pb & now; // 방금 뗌
  prev_pb = now;
  unsigned long t = millis();

  for (byte i = 0; i < 3; i++) {
    byte mask = 0x04 << i;
    if (fell & mask) {
      press_at[i] = t;
    }
    if (rose & mask) {
      unsigned long held = t - press_at[i];
      if (held >= LONG_MS) {
        ev_long |= (1 << i);
      } else if (held >= BOUNCE_MS) {
        ev_short |= (1 << i);
      }
    }
  }
}

// ══════════════════════════════════════════════════
//  서보 2개 : Timer1 CTC 20ms                     (10차시)
// ══════════════════════════════════════════════════
// 0ms        COMPA : 서보 1 (A0) HIGH, OCR1B = 서보 1 펄스
// t1         COMPB : 서보 1 LOW, 서보 2 (D4) HIGH, OCR1B = t1 + 서보 2 펄스
// t1 + t2    COMPB : 서보 2 LOW  -> 펄스 2개가 끝난 시각 기록 (최대 약 5ms)
volatile unsigned int pulse_ticks[2] = {1000 * 2, 1000 * 2};
volatile byte servo_phase = 0;
volatile bool pulse_done = false;
volatile unsigned long pulse_end_ms = 0;

ISR(TIMER1_COMPA_vect) {
  PORTC |= (1 << PORTC0); // 서보 1 펄스 시작
  servo_phase = 0;
  OCR1B = pulse_ticks[0];
}

ISR(TIMER1_COMPB_vect) {
  if (servo_phase == 0) {
    PORTC &= ~(1 << PORTC0); // 서보 1 끝
    PORTD |= (1 << PORTD4);  // 서보 2 시작
    OCR1B = pulse_ticks[0] + pulse_ticks[1];
    servo_phase = 1;
  } else if (servo_phase == 1) {
    PORTD &= ~(1 << PORTD4); // 서보 2 끝
    servo_phase = 2;
    pulse_done = true;
    pulse_end_ms = millis();
  }
}

void servo_begin() {
  DDRC |= (1 << DDC0);
  PORTC &= ~(1 << PORTC0);
  DDRD |= (1 << DDD4);
  PORTD &= ~(1 << PORTD4);
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11); // CTC, 8분주 (0.5us)
  TCNT1 = 0;
  OCR1A = 39999; // 20ms
  OCR1B = pulse_ticks[0];
  TIFR1 = (1 << OCF1A) | (1 << OCF1B);
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);
  interrupts();
}

void servo_write(byte idx, int angle) { // idx 0 = 서보 1 (조도센서), 1 = 서보 2 (팔)
  unsigned int us = 500 + (long)angle * 1900 / 180;
  noInterrupts(); // 2바이트 변수
  pulse_ticks[idx] = us * 2;
  interrupts();
}

// 인터럽트를 끄는 작업(NeoPixel show, DHT22 읽기)은 서보 펄스가 막 끝난 뒤에만 한다.
// 두 펄스가 끝나고 8ms 안이면 다음 주기까지 7ms 넘게 남아 겹치지 않는다.
bool quiet_window() {
  noInterrupts();
  bool ok = pulse_done && (millis() - pulse_end_ms < 8);
  interrupts();
  return ok;
}

void used_window() {
  noInterrupts();
  pulse_done = false;
  interrupts();
}

// ══════════════════════════════════════════════════
//  Timer2 : 모터 PWM + 부저                      (6 · 11차시)
// ══════════════════════════════════════════════════
// Fast PWM, TOP 255, 8분주 -> 16MHz / (8 x 256) = 7812.5Hz
volatile byte buzz_half = 0;         // 오버플로 몇 번마다 부저 핀을 뒤집나 (0 = 꺼짐)
volatile byte buzz_cnt = 0;
volatile unsigned int buzz_left = 0; // 남은 오버플로 수 (소리 길이)

ISR(TIMER2_OVF_vect) {
  if (buzz_half == 0) {
    return;
  }
  if (++buzz_cnt >= buzz_half) {
    buzz_cnt = 0;
    PORTC ^= (1 << PORTC2); // 부저 핀 뒤집기 -> 주파수 = 7812.5 / (2 x half)
  }
  if (--buzz_left == 0) {
    buzz_half = 0;
    PORTC &= ~(1 << PORTC2);
  }
}

void timer2_begin() {
  DDRD |= (1 << DDD3); // PWMA
  PORTD &= ~(1 << PORTD3);
  DDRC |= (1 << DDC2); // 부저
  PORTC &= ~(1 << PORTC2);
  TCCR2A = (1 << WGM21) | (1 << WGM20); // Fast PWM (모드 3), OC2B 는 아직 연결 안 함
  TCCR2B = (1 << CS21);                 // 8분주
  OCR2B = 0;
  TIMSK2 = (1 << TOIE2); // 오버플로 인터럽트 (부저)
}

// 듀티 0 ~ 255.  0 이면 핀을 타이머에서 떼고 LOW 로 (Fast PWM 은 0 이어도 아주 짧게 켜진다)
void pwm_write(byte duty) {
  if (duty == 0) {
    TCCR2A &= ~(1 << COM2B1);
    PORTD &= ~(1 << PORTD3);
  } else {
    OCR2B = duty;
    TCCR2A |= (1 << COM2B1); // 비반전 출력
  }
}

// half : 3 = 1302Hz, 4 = 977Hz, 5 = 781Hz, 6 = 651Hz, 7 = 558Hz, 8 = 488Hz, 16 = 244Hz
void beep(byte half, unsigned int ms) {
  noInterrupts();
  buzz_left = (unsigned long)ms * 7812 / 1000;
  buzz_cnt = 0;
  buzz_half = half;
  interrupts();
}

bool beeping() {
  return buzz_half != 0;
}

// ══════════════════════════════════════════════════
//  색 측정                                (5차시 ADC + 7차시 NeoPixel)
// ══════════════════════════════════════════════════
int read_cds() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(CDS_PIN);
  }
  return sum / 8;
}

void ring_show_safe() { // 서보 펄스와 겹치지 않을 때까지 최대 25ms 기다렸다가 보낸다
  unsigned long t = millis();
  while (!quiet_window() && millis() - t < 25) {
  }
  ring.show();
  used_window();
}

void ring_fill(byte r, byte g, byte b, byte w) {
  for (int i = 0; i < RING_COUNT; i++) {
    ring.setPixelColor(i, ring.Color(r, g, b, w));
  }
  ring_show_safe();
}

// 끔 -> R -> 끔 -> G -> 끔 -> B -> 끔.  각 색에서 앞뒤 "끔" 평균(주변광)을 뺀 값 3개
void measure_raw(int out[3]) {
  int off[4];
  ring_fill(0, 0, 0, 0);
  delay(SETTLE_MS);
  off[0] = read_cds();
  for (byte c = 0; c < 3; c++) {
    ring_fill(c == 0 ? MEASURE_LEVEL : 0, c == 1 ? MEASURE_LEVEL : 0, c == 2 ? MEASURE_LEVEL : 0, 0);
    delay(SETTLE_MS);
    int v = read_cds();
    ring_fill(0, 0, 0, 0);
    delay(SETTLE_MS);
    off[c + 1] = read_cds();
    out[c] = max(v - (off[c] + off[c + 1]) / 2, 0);
  }
}

// ── 보정 (EEPROM) ────────────────────────────────
struct Calibration {
  unsigned int magic;
  int black[3]; // 빈 받침대 (검게 칠함) = 새는 빛
  int white[3]; // 흰 종이
  float temp;   // 보정할 때 온도
};
const unsigned int CAL_MAGIC = 0xCA13;
Calibration cal;
bool cal_ok = false;     // 검정 + 흰색 보정이 끝난 값이 있다
bool black_done = false; // 이번에 검정을 쟀다 (흰색 보정의 조건)
bool recal_need = false; // 온도가 바뀌어 다시 보정해야 한다
byte cal_step = 0;       // SW3 길게 : 0 이면 검정, 1 이면 흰색
float temp_c = NAN, humi = NAN; // DHT22 가 5초마다 채운다

// 원뿔 통을 끼우고 받침대를 비운 채로 잰다
void cal_black() {
  measure_raw(cal.black);
  black_done = true;
  cal_step = 1;
  send_event(EVT_CAL_BLACK);
  beep(4, 100);
}

// 받침대에 흰 종이를 올리고 잰다
void cal_white() {
  if (!black_done && !cal_ok) { // 검정 기준이 한 번도 없다
    send_error(ERR_STATE);
    beep(16, 300);
    return;
  }
  int w[3];
  measure_raw(w);
  cal_step = 0;
  for (byte i = 0; i < 3; i++) {
    if (w[i] - cal.black[i] < 20) { // 흰색과 검정이 거의 같다 = 빛이 새거나 종이가 없음
      send_event(EVT_CAL_FAIL);
      beep(16, 400);
      return;
    }
  }
  for (byte i = 0; i < 3; i++) {
    cal.white[i] = w[i];
  }
  cal.temp = isnan(temp_c) ? 25.0 : temp_c; // 마지막으로 읽어 둔 온도
  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  cal_ok = true;
  recal_need = false;
  send_event(EVT_CAL_OK);
  beep(3, 150);
}

void normalize(const int raw[3], float n[3]) {
  for (byte c = 0; c < 3; c++) {
    int span = max(cal.white[c] - cal.black[c], 1);
    n[c] = constrain((float)(raw[c] - cal.black[c]) / span, 0.0, 1.0);
  }
}

// 0 = 성공, 1 = 물체 없음.  hue 는 무채색이면 -1
byte to_lamp(const float n[3], byte rgbw[4], int &hue) {
  float mx = max(n[0], max(n[1], n[2]));
  float mn = min(n[0], min(n[1], n[2]));
  if (n[0] + n[1] + n[2] < EMPTY_TOTAL) {
    return 1;
  }
  hue = -1;
  if ((mx - mn) / mx < GRAY_SAT) { // 무채색 -> 흰 조명 (W 채널)
    rgbw[0] = rgbw[1] = rgbw[2] = 0;
    rgbw[3] = 255;
    return 0;
  }
  float base = SAT_BOOST * mn;
  for (byte c = 0; c < 3; c++) {
    rgbw[c] = (byte)(255 * (n[c] - base) / (mx - base));
  }
  rgbw[3] = 0;

  float r = n[0], g = n[1], b = n[2], d = mx - mn, h;
  if (mx == r) {
    h = 60 * fmod((g - b) / d, 6);
  } else if (mx == g) {
    h = 60 * ((b - r) / d + 2);
  } else {
    h = 60 * ((r - g) / d + 4);
  }
  if (h < 0) {
    h += 360;
  }
  hue = (int)h;
  return 0;
}

// ══════════════════════════════════════════════════
//  무드등 + 상태 LED
// ══════════════════════════════════════════════════
enum { MODE_COPY, MODE_PALETTE, MODE_BREATH, MODE_COUNT };
byte mode = MODE_COPY;
byte target[4] = {0, 0, 0, 120};
float shown[4] = {0, 0, 0, 0};
byte copied[4] = {0, 0, 0, 120};
byte slots[SLOT_COUNT][4];
byte slot_used = 0, slot_next = 0, palette_idx = 0;
byte lamp_bright = 200; // PC 가 바꿀 수 있다
byte led_level = 0;     // 지금 색이 원색에 가까운 정도 0 ~ 255
float lamp_fade = 0;    // 0 = 꺼짐, 1 = 켜짐 (사람이 오가면 부드럽게)
bool overheat = false;
unsigned long last_frame = 0, last_palette = 0;

// 원색에 가까운 정도 = 채도 = (가장 큰 값 - 가장 작은 값) / 가장 큰 값.  흰색(W) 은 0
void set_target(const byte c[4]) {
  for (byte i = 0; i < 4; i++) {
    target[i] = c[i];
  }
  byte mx = max(c[0], max(c[1], c[2]));
  byte mn = min(c[0], min(c[1], c[2]));
  led_level = mx == 0 ? 0 : (long)(mx - mn) * 255 / mx;
}

void lamp_update(bool lamp_on) {
  unsigned long now = millis();
  if (now - last_frame < 20 || !quiet_window()) { // 20ms 마다, 서보 펄스와 겹치지 않을 때
    return;
  }
  last_frame = now;

  if (mode == MODE_PALETTE && slot_used > 0 && now - last_palette >= 3000) {
    last_palette = now;
    palette_idx = (palette_idx + 1) % slot_used;
    set_target(slots[palette_idx]);
  }

  lamp_fade += ((lamp_on ? 1.0 : 0.0) - lamp_fade) * 0.05; // 약 1초에 걸쳐 켜지고 꺼짐
  float level = lamp_bright * lamp_fade * (overheat ? 0.5 : 1.0);
  if (mode == MODE_BREATH) {
    int ph = (now / 8) % 500;
    int tri = ph < 250 ? ph : 500 - ph;
    level = level * (50 + tri * 2) / 550;
  }

  for (byte i = 0; i < 4; i++) {
    shown[i] += (target[i] - shown[i]) * 0.1;
  }
  for (int p = 0; p < RING_COUNT; p++) {
    ring.setPixelColor(p, ring.Color(shown[0] * level / 255, shown[1] * level / 255,
                                     shown[2] * level / 255, shown[3] * level / 255));
  }
  ring.show();
  used_window();
}

void led_write(byte level) {
  analogWrite(LED_PIN, 255 - level); // Active Low
}

// ══════════════════════════════════════════════════
//  단계 : 평소 / 측정 준비
// ══════════════════════════════════════════════════
enum { PH_NORMAL, PH_READY };
byte phase = PH_NORMAL;
int arm_now = ARM_HIGH, arm_target = ARM_HIGH;
byte arm_fixed = 0; // 0 = 손 따라가기, 그 밖 = PC 가 정한 각도
unsigned long last_arm = 0;

void arm_update() { // 20ms 마다 목표 각도로 ARM_STEP 씩
  if (millis() - last_arm < 20) {
    return;
  }
  last_arm = millis();
  int goal = (phase == PH_READY) ? ARM_MEASURE : (arm_fixed ? arm_fixed : arm_target);
  if (arm_now < goal) {
    arm_now = min(arm_now + ARM_STEP, goal);
  } else if (arm_now > goal) {
    arm_now = max(arm_now - ARM_STEP, goal);
  }
  servo_write(1, arm_now);
}

void prepare() {
  phase = PH_READY;
  cal_step = 0;
  servo_write(0, CDS_DOWN); // 조도센서를 내린다
  send_event(EVT_READY);
  beep(5, 120);
}

void finish() { // 통 · 슬리브를 뺀 뒤
  phase = PH_NORMAL;
  servo_write(0, CDS_UP); // 조도센서를 링 높이로
  send_event(EVT_NORMAL);
  beep(7, 120);
}

// ══════════════════════════════════════════════════
//  초음파 : 사람 감지 + 손 따라가기 + 안전 정지      (9차시)
// ══════════════════════════════════════════════════
unsigned long last_sonar = 0, last_seen = 0, clear_since = 0;
bool lamp_on = true;
bool hand_stop = false;
int last_cm = 999; // PC 로 보낼 마지막 거리 (999 = 없음)

void sonar_update() {
  if (millis() - last_sonar < 100) { // 측정 간격 60ms 이상
    return;
  }
  unsigned long now = last_sonar = millis();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseInLong(ECHO_PIN, HIGH, 150 * 58UL); // 150cm 까지. micros 기반이라 인터럽트에 강하다
  int cm = (t == 0) ? 999 : t / 58;
  last_cm = cm;

  if (cm < PRESENCE_CM) {
    last_seen = now;
  }
  bool was_on = lamp_on;
  lamp_on = now - last_seen < ABSENT_MS;
  if (lamp_on != was_on) {
    send_event(lamp_on ? EVT_PRESENT : EVT_ABSENT);
  }

  // 손 따라가기 : 가까우면 팔을 내리고 멀면 올린다. 범위 밖이면 마지막 각도 유지
  if (cm >= FOLLOW_NEAR_CM && cm <= FOLLOW_FAR_CM) {
    arm_target = map(cm, FOLLOW_NEAR_CM, FOLLOW_FAR_CM, ARM_LOW, ARM_HIGH);
  }

  if (cm < HAND_STOP_CM) {
    if (!hand_stop) {
      send_event(EVT_HAND_STOP);
      beep(16, 200);
    }
    hand_stop = true;
    clear_since = 0;
  } else if (hand_stop && cm >= HAND_CLEAR_CM) {
    if (clear_since == 0) {
      clear_since = now;
    } else if (now - clear_since >= CLEAR_MS) {
      hand_stop = false;
      send_event(EVT_HAND_CLEAR);
    }
  }
}

// ══════════════════════════════════════════════════
//  진열대 모터 : 릴레이 + TB6612                (11 · 12차시)
// ══════════════════════════════════════════════════
// 켤 때 : 릴레이 ON (VM 공급) -> 100ms 뒤 모터 출발
// 끌 때 : 모터를 먼저 세우고 (손이면 브레이크) -> 0.8초 뒤 전류가 없을 때 릴레이 OFF
enum { M_OFF, M_POWERING, M_RUN, M_STOPPING };
byte m_state = M_OFF;
unsigned long m_since = 0;
bool relay_on = false;
unsigned long relay_changed = 0;
bool turn_enabled = true; // PC 가 끌 수 있다
byte turn_fixed = 0;      // 0 = 가변저항 따름, 90 ~ 255 = PC 가 정한 듀티
byte duty_now = 0;

void relay_write(bool on) {
  relay_on = on;
  relay_changed = millis();
  digitalWrite(RELAY_PIN, on ? HIGH : LOW); // 점퍼 H
}

void motor_forward(byte duty) {
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(AIN1_PIN, HIGH);
  pwm_write(duty);
}

void motor_stop() { // 정지 : 출력 끊김, 관성으로 돌다 멈춤 (PWMA 는 H 여야 한다)
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  pwm_write(255);
}

void motor_brake() { // 브레이크 : 모터 양 끝 단락, 빨리 멈춤
  digitalWrite(AIN1_PIN, HIGH);
  digitalWrite(AIN2_PIN, HIGH);
  pwm_write(255);
}

byte want_duty() { // PC 고정 속도가 있으면 그 값, 없으면 가변저항 (5% 미만이면 0 = 끔)
  if (!turn_enabled) {
    return 0;
  }
  if (turn_fixed) {
    return turn_fixed;
  }
  int adc = analogRead(POT_PIN);
  if (adc < 50) {
    return 0;
  }
  return map(adc, 50, 1023, MIN_DUTY, 255);
}

void motor_update() {
  unsigned long now = millis();
  byte duty = want_duty();
  bool want = lamp_on && !hand_stop && phase == PH_NORMAL && duty > 0; // 준비 중에는 원뿔 통을 끼우므로 멈춤

  if (m_state == M_OFF) {
    if (want && now - relay_changed >= RELAY_HOLD_MS) {
      relay_write(true);
      m_state = M_POWERING;
      m_since = now;
    }
  } else if (m_state == M_POWERING) {
    if (now - m_since >= 100) { // 릴레이 동작 최대 10ms + 여유
      motor_forward(duty);
      m_state = M_RUN;
    }
  } else if (m_state == M_RUN) {
    if (!want) {
      if (hand_stop) {
        motor_brake();
      } else {
        motor_stop();
      }
      m_state = M_STOPPING;
      m_since = now;
    } else {
      pwm_write(duty);
    }
  } else { // M_STOPPING
    if (want) {
      motor_forward(duty);
      m_state = M_RUN;
    } else if (now - m_since >= 800 && now - relay_changed >= RELAY_HOLD_MS) {
      relay_write(false);
      m_state = M_OFF;
    }
  }
  duty_now = (m_state == M_RUN) ? duty : 0;
}

// ══════════════════════════════════════════════════
//  온습도                                       (8차시)
// ══════════════════════════════════════════════════
unsigned long last_dht = 0;

// 라이브러리가 읽는 약 5ms 동안 인터럽트를 끈다 -> 서보 펄스가 끝난 직후, 부저가 쉴 때만
void dht_update() {
  if (millis() - last_dht < 5000 || beeping() || !quiet_window()) {
    return;
  }
  last_dht = millis();
  dht.read(true);
  used_window();
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    return; // 읽기 실패 : STATUS 에 "없음" 으로 나간다
  }
  temp_c = t;
  humi = h;
  bool was = overheat;
  overheat = t > OVERHEAT_C;
  if (overheat && !was) {
    send_event(EVT_OVERHEAT);
  }
  // 원뿔 통을 끼워야 보정할 수 있으므로 자동 보정 대신 알린다
  if (cal_ok && !recal_need && fabs(t - cal.temp) >= RECAL_DELTA_C) {
    recal_need = true;
    send_event(EVT_RECAL_NEED);
    beep(6, 300);
  }
}

// ══════════════════════════════════════════════════
//  PC 로 보내는 상태 · 결과
// ══════════════════════════════════════════════════
void send_status() {
  byte d[STATUS_LEN];
  int t10 = isnan(temp_c) ? (int)0x8000 : (int)(temp_c * 10);
  d[0] = t10 >> 8;
  d[1] = t10 & 0xFF;
  d[2] = isnan(humi) ? 255 : (byte)humi;
  unsigned int cm = last_cm >= 999 ? 0xFFFF : last_cm;
  d[3] = cm >> 8;
  d[4] = cm & 0xFF;
  d[5] = (lamp_on ? FLAG_PERSON : 0) | (hand_stop ? FLAG_HAND : 0) | (overheat ? FLAG_OVERHEAT : 0) |
         (cal_ok ? FLAG_CAL_OK : 0) | (relay_on ? FLAG_RELAY : 0) | (m_state == M_RUN ? FLAG_MOTOR : 0) |
         (turn_enabled ? FLAG_TURN_EN : 0) | (recal_need ? FLAG_RECAL : 0);
  d[6] = mode;
  d[7] = duty_now;
  for (byte i = 0; i < 4; i++) {
    d[8 + i] = target[i];
  }
  d[12] = lamp_bright;
  d[13] = phase | (cal_step << 1); // bit0 준비 중, bit1 다음 보정이 흰색 차례
  d[14] = arm_now;
  d[15] = arm_fixed;
  send_packet(RSP_STATUS, d, STATUS_LEN);
}

void send_result(const int raw[3], const float n[3], int hue, const byte rgbw[4]) {
  byte d[RESULT_LEN];
  for (byte c = 0; c < 3; c++) {
    d[c * 2] = raw[c] >> 8;
    d[c * 2 + 1] = raw[c] & 0xFF;
    d[6 + c] = (byte)(n[c] * 255);
  }
  unsigned int h = hue < 0 ? 0xFFFF : hue;
  d[9] = h >> 8;
  d[10] = h & 0xFF;
  for (byte i = 0; i < 4; i++) {
    d[11 + i] = rgbw[i];
  }
  send_packet(RSP_RESULT, d, RESULT_LEN);
}

// ══════════════════════════════════════════════════
//  동작
// ══════════════════════════════════════════════════
// 색을 재서 무드등을 그 색으로.  결과는 PC 로 (RESULT, 실패면 ERROR 8)
void copy_color() {
  int raw[3];
  float n[3];
  byte rgbw[4];
  int hue;

  measure_raw(raw);
  normalize(raw, n);
  if (to_lamp(n, rgbw, hue) != 0) {
    send_error(ERR_NO_OBJECT);
    beep(16, 400);
    return;
  }
  send_result(raw, n, hue, rgbw);

  for (byte i = 0; i < 4; i++) {
    copied[i] = rgbw[i];
  }
  mode = MODE_COPY;
  set_target(copied);
  static const byte notes[] = {8, 7, 6, 5, 4, 3}; // 색상 각도에 따라 낮은 음 -> 높은 음
  beep(hue < 0 ? 3 : notes[hue * 6 / 360], 150);
}

void save_slot() {
  for (byte i = 0; i < 4; i++) {
    slots[slot_next][i] = copied[i];
  }
  slot_next = (slot_next + 1) % SLOT_COUNT;
  if (slot_used < SLOT_COUNT) {
    slot_used++;
  }
  beep(3, 80);
}

void set_mode(byte m) {
  mode = m;
  if (mode != MODE_PALETTE || slot_used == 0) {
    set_target(copied);
  }
  last_palette = 0;
  beep(4, 60);
}

// ══════════════════════════════════════════════════
//  UART 받기 : 상태 기계                          (5차시)
// ══════════════════════════════════════════════════
enum { WAIT_STX, GET_CMD, GET_LEN, GET_DATA, GET_SUM, WAIT_ETX };
byte rx_state = WAIT_STX;
byte rx_cmd = 0, rx_len = 0, rx_idx = 0, rx_sum = 0;
byte rx_data[PROTO_MAX_DATA];
bool rx_ready = false;
unsigned long last_rx = 0;

void rx_decode() {
  if (rx_state != WAIT_STX && millis() - last_rx > PROTO_TIMEOUT_MS) {
    send_error(ERR_TIMEOUT); // 잘린 패킷
    rx_state = WAIT_STX;
  }

  while (Serial.available() > 0 && !rx_ready) {
    byte c = Serial.read();
    last_rx = millis();

    if (rx_state == WAIT_STX) {
      if (c == PROTO_STX) {
        rx_state = GET_CMD;
      }
    } else if (rx_state == GET_CMD) {
      rx_cmd = c;
      rx_sum = c;
      rx_state = GET_LEN;
    } else if (rx_state == GET_LEN) {
      rx_len = c;
      rx_idx = 0;
      rx_sum += c;
      if (rx_len > PROTO_MAX_DATA) {
        send_error(ERR_LEN);
        rx_state = WAIT_STX;
      } else {
        rx_state = rx_len == 0 ? GET_SUM : GET_DATA;
      }
    } else if (rx_state == GET_DATA) {
      rx_data[rx_idx++] = c; // 값이 STX, ETX 와 같아도 여기서는 자료다 (LEN 으로 끝을 안다)
      rx_sum += c;
      if (rx_idx == rx_len) {
        rx_state = GET_SUM;
      }
    } else if (rx_state == GET_SUM) {
      if (c == rx_sum) {
        rx_state = WAIT_ETX;
      } else {
        send_error(ERR_SUM);
        rx_state = WAIT_STX;
      }
    } else { // WAIT_ETX
      if (c == PROTO_ETX) {
        rx_ready = true;
      } else {
        send_error(ERR_ETX);
      }
      rx_state = WAIT_STX;
    }
  }
}

// LEN 이 맞는지 확인하고, 틀리면 오류를 보낸다
bool need_len(byte n) {
  if (rx_len != n) {
    send_error(ERR_DATA_LEN);
    return false;
  }
  return true;
}

// 준비 상태여야 하는 명령 (측정, 보정)
bool need_ready() {
  if (phase != PH_READY) {
    send_error(ERR_STATE);
    return false;
  }
  return true;
}

void run_command() {
  switch (rx_cmd) {
  case CMD_PING:
    if (need_len(0)) {
      send_ack(rx_cmd);
    }
    break;
  case CMD_GET_STATUS:
    if (need_len(0)) {
      send_status();
    }
    break;
  case CMD_MEASURE:
    if (need_len(0) && need_ready()) {
      send_ack(rx_cmd);
      copy_color();
    }
    break;
  case CMD_PREPARE:
    if (need_len(0)) {
      send_ack(rx_cmd);
      prepare();
    }
    break;
  case CMD_FINISH:
    if (need_len(0)) {
      send_ack(rx_cmd);
      finish();
    }
    break;
  case CMD_CAL_BLACK:
    if (need_len(0) && need_ready()) {
      send_ack(rx_cmd);
      cal_black();
    }
    break;
  case CMD_CAL_WHITE:
    if (need_len(0) && need_ready()) {
      send_ack(rx_cmd);
      cal_white();
    }
    break;
  case CMD_SET_MODE:
    if (!need_len(1)) {
      break;
    }
    if (rx_data[0] >= MODE_COUNT) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(rx_cmd);
    set_mode(rx_data[0]);
    break;
  case CMD_SET_COLOR:
    if (!need_len(4)) {
      break;
    }
    for (byte i = 0; i < 4; i++) {
      copied[i] = rx_data[i];
    }
    send_ack(rx_cmd);
    mode = MODE_COPY;
    set_target(copied);
    break;
  case CMD_SAVE_SLOT:
    if (need_len(0)) {
      send_ack(rx_cmd);
      save_slot();
    }
    break;
  case CMD_SET_TURN:
    if (!need_len(2)) {
      break;
    }
    if (rx_data[0] > 1 || (rx_data[1] != 0 && rx_data[1] < MIN_DUTY)) {
      send_error(ERR_VALUE); // 켜기는 0/1, 속도는 0 또는 90 ~ 255
      break;
    }
    send_ack(rx_cmd);
    turn_enabled = rx_data[0];
    turn_fixed = rx_data[1];
    break;
  case CMD_SET_BRIGHT:
    if (!need_len(1)) {
      break;
    }
    if (rx_data[0] < 10) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(rx_cmd);
    lamp_bright = rx_data[0];
    break;
  case CMD_SET_ARM:
    if (!need_len(1)) {
      break;
    }
    if (rx_data[0] != 0 && (rx_data[0] < ARM_LOW || rx_data[0] > ARM_HIGH)) {
      send_error(ERR_VALUE); // 0 = 손 따라가기, 그 밖은 ARM_LOW ~ ARM_HIGH
      break;
    }
    send_ack(rx_cmd);
    arm_fixed = rx_data[0];
    break;
  default:
    send_error(ERR_CMD);
  }
}

// ══════════════════════════════════════════════════
void setup() {
  Serial.begin(9600); // 8N1

  // 릴레이는 출력으로 바꾸기 전에 꺼진 값부터 (12차시)
  digitalWrite(RELAY_PIN, LOW);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);

  digitalWrite(LED_PIN, HIGH); // Active Low : 꺼짐
  pinMode(LED_PIN, OUTPUT);

  pinMode(10, INPUT_PULLUP);
  pinMode(11, INPUT_PULLUP);
  pinMode(12, INPUT_PULLUP);
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT2) | (1 << PCINT3) | (1 << PCINT4);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  ring.begin();
  dht.begin();
  timer2_begin();
  servo_write(0, CDS_UP); // 각도를 먼저 정하고 펄스 시작 (10차시)
  servo_write(1, arm_now);
  servo_begin();

  EEPROM.get(0, cal);
  cal_ok = cal.magic == CAL_MAGIC;
  if (!cal_ok) { // 보정 값이 없다 : 측정 준비 후 SW3 길게로 보정해야 한다
    beep(16, 300);
  }
  set_target(copied);
  last_seen = millis();
}

unsigned long last_status = 0;

void loop() {
  // 1. PC 명령
  rx_decode();
  if (rx_ready) {
    run_command();
    rx_ready = false;
  }

  // 2. 스위치 (ISR 이 세운 깃발)
  noInterrupts(); // 깃발을 읽고 지우는 사이에 ISR 이 끼어들지 않게
  byte s = ev_short, l = ev_long;
  ev_short = ev_long = 0;
  interrupts();

  if (s & 0x01) { // SW1 짧게 : 평소면 준비, 준비 중이면 측정
    send_event(EVT_SW1);
    if (phase == PH_NORMAL) {
      prepare();
    } else {
      copy_color();
    }
  }
  if ((l & 0x01) && phase == PH_READY) { // SW1 길게 : 복귀
    send_event(EVT_SW1);
    finish();
  }
  if (s & 0x02) {
    send_event(EVT_SW2);
    set_mode((mode + 1) % MODE_COUNT);
  }
  if (s & 0x04) {
    send_event(EVT_SW3);
    save_slot();
  }
  if (l & 0x04) { // SW3 길게 : 보정 (검정 -> 흰색 차례로)
    if (phase != PH_READY) {
      send_error(ERR_STATE);
      beep(16, 200);
    } else if (cal_step == 0) {
      cal_black();
    } else {
      cal_white();
    }
  }

  // 3. 센서
  sonar_update();
  dht_update();

  // 4. 출력
  motor_update();
  arm_update();
  lamp_update(lamp_on);
  bool alarm = overheat || hand_stop || recal_need;
  bool blink = (millis() / 250) % 2;
  led_write(alarm ? (blink ? 255 : 0) : (lamp_on ? led_level : 0));

  // 5. PC 로 상태
  if (millis() - last_status >= STATUS_MS) {
    last_status = millis();
    send_status();
  }
}
