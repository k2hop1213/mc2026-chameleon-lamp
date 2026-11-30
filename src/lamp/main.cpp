/*
  기말 프로젝트 - 카멜레온 무드등 v2  (수업 부품 전부 사용)

  물건을 후드에 대고 SW1 을 누르면 링이 그 물건 색으로 켜진다.
  무드등 아래 작은 회전 진열대가 천천히 돌고, 사람이 없으면 스스로 꺼진다.

  색을 아는 방법  (docs/카멜레온_무드등_원리.png)
    조도센서는 밝기만 안다 -> 링을 끔 / 빨강 / 초록 / 파랑 으로 바꿔 가며 4번 잰다.
    주변광을 빼고, 검정(빈 후드) ~ 흰색(보정판) 으로 0 ~ 1 로 맞춘 비율이 물건 색이다.

  부품과 역할
    NeoPixel 링     A4        측정할 때는 조명, 평소에는 무드등
    조도센서        A3        링 가운데.  5V -> GL5528 -> A3 -> 10kΩ -> GND
    서보 SG90       A0        흰색 보정판을 후드 아래로 넣고 빼기 (자동 보정)
    DHT22           D6        온도가 3℃ 넘게 바뀌면 자동 재보정, 40℃ 넘으면 밝기 제한
    초음파 HC-SR04  Trig A5, Echo D13   사람 감지 (켜짐 / 꺼짐), 손이 가까우면 진열대 안전 정지
    TB6612FNG       PWMA D3, AIN1 D7, AIN2 D8, STBY -> 5V    진열대 모터 속도 · 브레이크
    릴레이          IN D9     진열대 모터 전원(VM) 켜고 끄기
    가변저항        A1        진열대 회전 속도 (거의 0 이면 정지)
    부저            A2        측정음 (색마다 음 높이), 경보음
    LED             D2 측정 · 보정 중,  D4 회전 중,  D5 경보 (과열 켜짐, 안전 정지 깜빡임)
    SW1  D10        색 복사
    SW2  D11        모드  복사한 색 -> 저장한 색 돌려 보기 -> 숨쉬기
    SW3  D12        짧게 : 지금 색 저장 (4칸)    길게 : 다시 보정

  타이머 (3개뿐이라 나눠 쓴다)
    Timer0 : millis(), micros()
    Timer1 : 서보 펄스 20ms  (10차시 방식, 비교 일치 A/B 인터럽트)
    Timer2 : 모터 PWM (D3 = OC2B 하드웨어 출력, 7.8kHz)
             + 같은 타이머의 오버플로 인터럽트(초당 7812번)로 부저 핀을 뒤집어 소리를 낸다
             (실습의 tone() 은 Timer2 를 통째로 쓰므로 모터 PWM 과 같이 못 쓴다)
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <EEPROM.h>
#include <avr/interrupt.h>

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
const int LED_BUSY = 2;  // Active Low
const int LED_RUN = 4;
const int LED_ALARM = 5;
// 서보 A0 (PC0), 부저 A2 (PC2), 모터 PWMA D3 (PD3) 는 레지스터로 직접 다룬다
// SW1 ~ SW3 = D10 ~ D12 = PB2 ~ PB4 (PCINT)

// ── 설정 (테스트 후 고치는 값) ─────────────────────────
const int MEASURE_LEVEL = 200;   // 측정할 때 링 밝기
const int SETTLE_MS = 80;        // 색을 바꾸고 읽기까지 (테스트의 응답 시험으로 정한다)
const float EMPTY_TOTAL = 0.15;  // 보정값 합이 이보다 작으면 물체 없음
const float GRAY_SAT = 0.15;     // 세 값 차이가 이보다 작으면 무채색
const float SAT_BOOST = 0.6;     // 반사광은 연하므로 가장 작은 값을 이만큼 빼서 진하게

const int CARD_OUT = 10;         // 보정판 빠짐 (서보 각도)
const int CARD_IN = 100;         // 보정판이 후드 아래로 들어옴
const float RECAL_DELTA_C = 3.0; // 보정 때보다 이만큼 온도가 바뀌면 다시 보정
const float OVERHEAT_C = 40.0;   // 이보다 뜨거우면 밝기 절반

const int PRESENCE_CM = 100;     // 이 안에 사람이 있으면 켜짐
const unsigned long ABSENT_MS = 30000; // 이 시간 동안 아무도 없으면 꺼짐
const int HAND_STOP_CM = 10;     // 손이 이만큼 가까우면 진열대 정지
const int HAND_CLEAR_CM = 15;    // 이보다 멀어진 뒤
const unsigned long CLEAR_MS = 1500; // 이 시간이 지나면 다시 회전

const byte MIN_DUTY = 90;        // 이보다 낮으면 마찰 때문에 출발을 못 한다 (11차시)
const unsigned long RELAY_HOLD_MS = 3000; // 릴레이는 바뀐 뒤 3초 동안 다시 안 바꾼다 (12차시)

const int RING_COUNT = 16;
const int SLOT_COUNT = 4;
const int LAMP_LEVEL = 200;

Adafruit_NeoPixel ring(RING_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);

// ══════════════════════════════════════════════════
//  상태 LED                                     (1차시)
// ══════════════════════════════════════════════════
void led(int pin, bool on) {
  digitalWrite(pin, on ? LOW : HIGH); // Active Low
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
//  서보 : Timer1 CTC 20ms                         (10차시)
// ══════════════════════════════════════════════════
volatile unsigned int pulse_ticks = 1000 * 2;
volatile bool pulse_done = false;
volatile unsigned long pulse_end_ms = 0;

ISR(TIMER1_COMPA_vect) {
  PORTC |= (1 << PORTC0); // 펄스 시작
  OCR1B = pulse_ticks;
}

ISR(TIMER1_COMPB_vect) {
  PORTC &= ~(1 << PORTC0); // 펄스 끝
  pulse_done = true;
  pulse_end_ms = millis();
}

void servo_begin() {
  DDRC |= (1 << DDC0);
  PORTC &= ~(1 << PORTC0);
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11); // CTC, 8분주 (0.5us)
  TCNT1 = 0;
  OCR1A = 39999; // 20ms
  OCR1B = pulse_ticks;
  TIFR1 = (1 << OCF1A) | (1 << OCF1B);
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);
  interrupts();
}

void servo_write(int angle) {
  unsigned int us = 500 + (long)angle * 1900 / 180;
  noInterrupts(); // 2바이트 변수
  pulse_ticks = us * 2;
  interrupts();
}

// 인터럽트를 끄는 작업(NeoPixel show, DHT22 읽기)은 서보 펄스가 막 끝난 뒤에만 한다.
// 펄스가 끝나고 8ms 안이면 다음 펄스까지 10ms 가까이 남아 겹치지 않는다.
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
// OC2B(D3) 는 하드웨어가 듀티대로 켜고 끈다.  오버플로 인터럽트는 같은 주기로 7812번/초 불린다.
volatile byte buzz_half = 0;  // 오버플로 몇 번마다 부저 핀을 뒤집나 (0 = 꺼짐)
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
  TIMSK2 = (1 << TOIE2);                // 오버플로 인터럽트 (부저)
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

// 끔 -> R -> G -> B.  주변광을 뺀 값 3개.  약 0.4초
void measure_raw(int out[3]) {
  led(LED_BUSY, true);
  ring_fill(0, 0, 0, 0);
  delay(SETTLE_MS);
  int ambient = read_cds();
  for (byte c = 0; c < 3; c++) {
    ring_fill(c == 0 ? MEASURE_LEVEL : 0, c == 1 ? MEASURE_LEVEL : 0, c == 2 ? MEASURE_LEVEL : 0, 0);
    delay(SETTLE_MS);
    out[c] = max(read_cds() - ambient, 0);
  }
  ring_fill(0, 0, 0, 0);
  led(LED_BUSY, false);
}

// ── 보정 (EEPROM) ────────────────────────────────
struct Calibration {
  unsigned int magic;
  int black[3]; // 빈 후드 = 새는 빛
  int white[3]; // 흰 보정판
  float temp;   // 보정할 때 온도
};
const unsigned int CAL_MAGIC = 0xCA12;
Calibration cal;
bool cal_ok = false;
float temp_c = NAN, humi = NAN; // DHT22 가 5초마다 채운다

// 서보가 보정판을 넣었다 뺐다 하며 검정 · 흰색을 잰다.  약 2초.  후드 앞에 물건이 없어야 한다
bool calibrate() {
  Serial.println(F("[보정] 후드를 비워 두세요"));
  servo_write(CARD_OUT);
  delay(400);
  measure_raw(cal.black);

  servo_write(CARD_IN); // 흰 보정판을 후드 아래로
  delay(500);
  measure_raw(cal.white);
  servo_write(CARD_OUT);
  delay(300);

  for (byte c = 0; c < 3; c++) {
    if (cal.white[c] - cal.black[c] < 20) { // 흰색과 검정이 거의 같다 = 빛이 새거나 보정판이 안 들어옴
      Serial.println(F("[보정] 실패 : 흰색과 검정 차이가 너무 작다"));
      beep(16, 400);
      return false;
    }
  }
  // 마지막으로 읽어 둔 온도를 쓴다 (여기서 새로 읽으면 인터럽트가 꺼져 서보 펄스와 겹칠 수 있다)
  float t = isnan(temp_c) ? dht.readTemperature() : temp_c;
  cal.temp = isnan(t) ? 25.0 : t;
  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  cal_ok = true;

  Serial.print(F("[보정] 완료  black "));
  for (byte c = 0; c < 3; c++) {
    Serial.print(cal.black[c]);
    Serial.print(' ');
  }
  Serial.print(F(" white "));
  for (byte c = 0; c < 3; c++) {
    Serial.print(cal.white[c]);
    Serial.print(' ');
  }
  Serial.print(F(" 온도 "));
  Serial.println(cal.temp, 1);
  beep(3, 150);
  return true;
}

void normalize(const int raw[3], float n[3]) {
  for (byte c = 0; c < 3; c++) {
    int span = max(cal.white[c] - cal.black[c], 1);
    n[c] = constrain((float)(raw[c] - cal.black[c]) / span, 0.0, 1.0);
  }
}

// 0 = 성공, 1 = 물체 없음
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

const char *hue_name(int hue) {
  if (hue < 0) return "흰색";
  if (hue < 15 || hue >= 345) return "빨강";
  if (hue < 45) return "주황";
  if (hue < 70) return "노랑";
  if (hue < 160) return "초록";
  if (hue < 200) return "청록";
  if (hue < 260) return "파랑";
  if (hue < 300) return "보라";
  return "분홍";
}

// ══════════════════════════════════════════════════
//  무드등
// ══════════════════════════════════════════════════
enum { MODE_COPY, MODE_PALETTE, MODE_BREATH, MODE_COUNT };
byte mode = MODE_COPY;
byte target[4] = {0, 0, 0, 120};
float shown[4] = {0, 0, 0, 0};
byte copied[4] = {0, 0, 0, 120};
byte slots[SLOT_COUNT][4];
byte slot_used = 0, slot_next = 0, palette_idx = 0;
float lamp_fade = 0; // 0 = 꺼짐, 1 = 켜짐 (사람이 오가면 부드럽게)
bool overheat = false;
unsigned long last_frame = 0, last_palette = 0;

void set_target(const byte c[4]) {
  for (byte i = 0; i < 4; i++) {
    target[i] = c[i];
  }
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
  float level = LAMP_LEVEL * lamp_fade * (overheat ? 0.5 : 1.0);
  if (mode == MODE_BREATH) {
    int phase = (now / 8) % 500;
    int tri = phase < 250 ? phase : 500 - phase;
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

// ══════════════════════════════════════════════════
//  초음파 : 사람 감지 + 안전 정지                    (9차시)
// ══════════════════════════════════════════════════
unsigned long last_sonar = 0, last_seen = 0, clear_since = 0;
bool lamp_on = true;
bool hand_stop = false;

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

  if (cm < PRESENCE_CM) {
    last_seen = now;
  }
  lamp_on = now - last_seen < ABSENT_MS;

  if (cm < HAND_STOP_CM) {
    if (!hand_stop) {
      Serial.println(F("[안전] 손이 가깝다 -> 진열대 정지"));
      beep(16, 200);
    }
    hand_stop = true;
    clear_since = 0;
  } else if (hand_stop && cm >= HAND_CLEAR_CM) {
    if (clear_since == 0) {
      clear_since = now;
    } else if (now - clear_since >= CLEAR_MS) {
      hand_stop = false;
    }
  }
}

// ══════════════════════════════════════════════════
//  진열대 모터 : 릴레이 + TB6612                (11 · 12차시)
// ══════════════════════════════════════════════════
// 켤 때 : 릴레이 ON (VM 공급) -> 100ms 뒤 모터 출발
// 끌 때 : 모터를 먼저 세우고 (손이면 브레이크) -> 0.8초 뒤 전류가 없을 때 릴레이 OFF
//         전류가 흐를 때 접점을 끊으면 불꽃으로 접점이 상한다
enum { M_OFF, M_POWERING, M_RUN, M_STOPPING };
byte m_state = M_OFF;
unsigned long m_since = 0;
bool relay_on = false;
unsigned long relay_changed = 0;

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

byte pot_duty() { // 가변저항 5% 미만이면 0 (회전 끔), 나머지는 MIN_DUTY ~ 255
  int adc = analogRead(POT_PIN);
  if (adc < 50) {
    return 0;
  }
  return map(adc, 50, 1023, MIN_DUTY, 255);
}

void motor_update(bool busy) {
  unsigned long now = millis();
  byte duty = pot_duty();
  bool want = lamp_on && !hand_stop && !busy && duty > 0;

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
      motor_forward(duty); // 릴레이를 끄기 전에 다시 원하면 그대로 출발
      m_state = M_RUN;
    } else if (now - m_since >= 800 && now - relay_changed >= RELAY_HOLD_MS) {
      relay_write(false);
      m_state = M_OFF;
    }
  }
  led(LED_RUN, m_state == M_RUN);
}

// ══════════════════════════════════════════════════
//  온습도                                       (8차시)
// ══════════════════════════════════════════════════
unsigned long last_dht = 0;

// 라이브러리가 읽는 약 5ms 동안 인터럽트를 끈다 -> 서보 펄스가 끝난 직후, 부저가 쉴 때만
bool dht_update() { // 다시 보정해야 하면 true
  if (millis() - last_dht < 5000 || beeping() || !quiet_window()) {
    return false;
  }
  last_dht = millis();
  dht.read(true);
  used_window();
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    Serial.println(F("[DHT22] 읽기 실패"));
    return false;
  }
  temp_c = t;
  humi = h;
  overheat = t > OVERHEAT_C;
  return cal_ok && fabs(t - cal.temp) >= RECAL_DELTA_C;
}

// ══════════════════════════════════════════════════
//  동작
// ══════════════════════════════════════════════════
void copy_color() {
  int raw[3];
  float n[3];
  byte rgbw[4];
  int hue;

  measure_raw(raw);
  normalize(raw, n);
  Serial.print(F("raw "));
  for (byte c = 0; c < 3; c++) {
    Serial.print(raw[c]);
    Serial.print(' ');
  }
  Serial.print(F("| 보정 "));
  for (byte c = 0; c < 3; c++) {
    Serial.print(n[c], 2);
    Serial.print(' ');
  }

  if (to_lamp(n, rgbw, hue) != 0) {
    Serial.println(F("-> 물체 없음"));
    beep(16, 400);
    return;
  }
  Serial.print(F("-> "));
  Serial.println(hue_name(hue));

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
  Serial.print(F("저장 : "));
  Serial.println(slot_used);
  beep(3, 80);
}

void next_mode() {
  mode = (mode + 1) % MODE_COUNT;
  if (mode != MODE_PALETTE || slot_used == 0) {
    set_target(copied);
  }
  last_palette = 0;
  Serial.print(F("모드 : "));
  Serial.println(mode == MODE_COPY ? F("복사한 색") : mode == MODE_PALETTE ? F("저장한 색 돌려 보기") : F("숨쉬기"));
  beep(4, 60);
}

unsigned long last_log = 0;

void log_status() {
  if (millis() - last_log < 5000) {
    return;
  }
  last_log = millis();
  Serial.print(F("온도 "));
  Serial.print(temp_c, 1);
  Serial.print(F("C 습도 "));
  Serial.print(humi, 0);
  Serial.print(F("% | 사람 "));
  Serial.print(lamp_on ? F("O") : F("X"));
  Serial.print(F(" | 진열대 "));
  Serial.print(m_state == M_RUN ? F("회전") : F("멈춤"));
  Serial.print(F(" | 릴레이 "));
  Serial.println(relay_on ? F("ON") : F("OFF"));
}

void setup() {
  Serial.begin(9600);

  // 릴레이는 출력으로 바꾸기 전에 꺼진 값부터 (12차시)
  digitalWrite(RELAY_PIN, LOW);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);

  int leds[] = {LED_BUSY, LED_RUN, LED_ALARM};
  for (int p : leds) {
    digitalWrite(p, HIGH); // Active Low : 꺼짐
    pinMode(p, OUTPUT);
  }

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
  servo_write(CARD_OUT); // 각도를 먼저 정하고 펄스 시작 (10차시)
  servo_begin();

  EEPROM.get(0, cal);
  cal_ok = cal.magic == CAL_MAGIC;
  last_seen = millis();
  Serial.println(F("카멜레온 무드등 v2 : SW1 색 복사, SW2 모드, SW3 저장 (길게 : 보정)"));

  calibrate(); // 켤 때마다 자동 보정 (후드 앞을 비워 둔다)
}

void loop() {
  noInterrupts(); // 깃발을 읽고 지우는 사이에 ISR 이 끼어들지 않게
  byte s = ev_short, l = ev_long;
  ev_short = ev_long = 0;
  interrupts();

  if (s & 0x01) {
    copy_color();
  }
  if (s & 0x02) {
    next_mode();
  }
  if (s & 0x04) {
    save_slot();
  }
  bool recal = (l & 0x04) != 0;

  sonar_update();
  if (dht_update()) {
    Serial.println(F("[보정] 온도가 바뀌어 다시 보정"));
    recal = true;
  }
  if (recal) {
    motor_update(true); // 보정하는 동안은 진열대를 세운다
    calibrate();
  }

  motor_update(false);
  lamp_update(lamp_on);

  bool blink = (millis() / 250) % 2;
  led(LED_ALARM, overheat || (hand_stop && blink));
  log_status();
}
