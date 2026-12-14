/*
  기말 프로젝트 - 카멜레온 무드등

  켤 때 : 팔이 측정 각도(65도)로 내려와 있다.
  손    : 초음파에 손을 대고 있는 동안 팔이 조금씩 움직이고, 떼면 그 각도에서 멈춘다.
          다음에 손을 대면 반대 방향으로 (0도 = 끝까지 올림 ~ 65도 = 내림).
  평소 : 스탠드 무드등. 가변저항 = 무드등(링) 밝기.  아래 진열대는 정해진 속도로 돈다 (손이 10cm 안이면 멈춤).
  D3 버튼 : 진열대 켬 <-> 끔 (켤 때는 켜짐)
  측정 : 팔이 65도가 아니면 65도로 내려 빛을 막고 색을 잰다.  끝나면 팔을 0도(끝까지)로 올린다.

  SW1 : 측정 -> 무드등을 그 색으로
  SW2 : 흰 기준 측정 (흰 종이)
  SW3 : 빈 받침대 측정 (검정)          -> SW3, SW2 순서로 먼저 해 둔다
        보정 값은 PC 에 나온 값을 아래 "3. 보정 기준값" 에 옮겨 적는다
  PC  : 위 버튼과 같은 일 + 모터 수동 모드 (팔 · 조도센서 서보, 진열대를 PC 로만 움직임).
        MANUAL 로 켜고 AUTO 로 끈다 (모터 명령을 받아도 켜짐).  측정 · 보정을 하면 풀린다

  핀
    NeoPixel A4   조도센서 A3   가변저항 A1   부저 A2   서보1 A0   서보2 D4
    초음파 Trig A5 / Echo D13   DHT22 D2   LED D5 (Active Low)
    TB6612 PWMA D6, AIN1 D7, AIN2 D8 (STBY -> 5V)   릴레이 IN D9
    SW1 ~ SW3 D10 ~ D12   진열대 버튼 D3 (INT1)   UART D0, D1

  구역
     1 ~ 3  핀, 설정값, 보정 기준값
     4  UART 보내기          5  스위치 · 인터럽트  6  서보 2개
     7  부저                 8  무드등 + LED      9  색 재기 (링 + 조도센서)
    10  초음파              11  진열대            12  측정 순서 (팔 내림 -> 재기 -> 팔 올림)
    13  온습도              14  UART 받기 + 명령  15  setup / loop
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <Servo.h>

#include "protocol.h"

// =============================================================
//  1. 하드웨어 설정
// =============================================================
const int NEO_PIN = A4;       // NeoPixel 링
const int CDS_PIN = A3;       // 조도센서
const int POT_PIN = A1;       // 가변저항
const int BUZZER_PIN = A2;    // 수동 부저
const int SERVO_CDS_PIN = A0; // 서보1 : 조도센서 높이
const int SERVO_ARM_PIN = 4;  // 서보2 : 팔 각도
const int TRIG_PIN = A5;      // 초음파
const int ECHO_PIN = 13;
const int DHT_PIN = 2;
const int LED_PIN = 5;        // Active Low, PWM
const int PWMA_PIN = 6;       // TB6612 속도 (PWM)
const int AIN1_PIN = 7;       // TB6612 방향
const int AIN2_PIN = 8;
const int RELAY_PIN = 9;
const int SW_PIN[3] = {10, 11, 12}; // SW1 ~ SW3
const int TABLE_BTN_PIN = 3;        // 진열대 버튼 : D3 - 버튼 - GND.  D3 = 외부 인터럽트 INT1

const int RING_COUNT = 16;
const int RELAY_ON = HIGH; // 점퍼 H
const int RELAY_OFF = LOW;

Adafruit_NeoPixel ring(RING_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);
Servo servo_cds; // 서보1
Servo servo_arm; // 서보2

// =============================================================
//  2. 설정값 (테스트 후 고친다)
// =============================================================
const int MEASURE_LEVEL = 200;  // 측정할 때 링 밝기
const int SETTLE_MS = 300;      // 색을 바꾸고 읽기까지 (테스트 코드 SW2 로 정한다)
const float EMPTY_TOTAL = 0.15; // 세 값 합이 이보다 작으면 물체 없음
const float SAT_CUT = 0.7;      // 색 보정 : 가장 작은 색에서 (그 값 x SAT_CUT) 을 빼고, 뺀 만큼 가장 큰 색에 더한다 (0 = 안 함)
const float COLOR_GAMMA = 2.0;  // 색 보정 전에 0 ~ 1 값을 이 제곱으로 (작은 값일수록 더 줄어 가운데 색이 낮아진다)
const float GRAY_DIFF = 0.12;   // 가장 큰 값 - 가장 작은 값이 이보다 작으면 흰색 · 회색 -> W LED 로

const int CDS_UP = 160;     // 서보1 : 조도센서가 링 면 높이 (평소)
const int CDS_DOWN = 20;    // 서보1 : 링 면 8mm 아래 (측정할 때)
// 서보2 (팔) : 각도가 작을수록 머리가 올라간다.  측정 각도 65 보다 더 내려가지 않는다
const int ARM_MIN = 0;      // 서보2 : 움직일 수 있는 범위 (수동 · 자동 모두)
const int ARM_MAX = 65;     //         = 측정 각도.  이보다 크면 너무 내려간다
const int ARM_MEASURE = 65; // 서보2 : 측정 각도 (내려와서 빛을 막음).  켤 때도 이 각도
const int ARM_UP = 0;       // 서보2 : 끝까지 올라간 자세 (측정이 끝날 때, 손으로 올릴 때)
const int ARM_SETTLE_MS = 500; // 팔이 내려온 뒤 흔들림이 멎을 때까지 더 기다림
const float ARM_UP_DPS = 80;    // 측정이 끝나고 팔을 올릴 때 속도 (도/초, 65도 약 1초)
const float ARM_DOWN_DPS = 30;  // 측정하러 내릴 때 속도 (머리 무게에 밀려 떨리지 않게 천천히, 65도 약 2.5초)
const int CDS_SWEEP_MS = 5;    // 같은 때 조도센서가 1도 움직이는 시간 (140도 약 0.7초)
                               // 한 번에 확 움직이면 그 충격에 차광 슬리브가 빠진다
const float ARM_HAND_DPS = 20;  // 손을 대고 있는 동안 팔 속도 (도/초, 0 -> 65 약 3초)
const int ARM_FRAME_MS = 20;    // 팔 위치를 바꾸는 간격 = 서보 펄스 주기 (서보는 20ms 마다 한 번 신호를 받는다)
const float ARM_EASE_DEG = 10;  // 측정 자세로 들어가고 나올 때 출발 · 도착 10도는 속도를 30% 까지 줄인다
// 팔은 1도씩 툭툭 움직이면 (움직였다 멈췄다) 떨려서, 20ms 마다 펄스 폭 (us) 으로 조금씩 움직인다
const int SERVO_MIN_US = 500, SERVO_MAX_US = 2400; // 0도, 180도 펄스 폭 (10차시)

const int TABLE_DUTY = 150;   // 진열대 속도 (TABLE_MIN ~ 255)
const int TABLE_MIN = 90;     // 이보다 낮으면 모터가 출발 못 함 -> PC 속도 명령은 0 (멈춤) 또는 90 ~ 255 만
const int BRIGHT_MIN = 10;    // PC 로 정하는 밝기의 최소 (너무 어두우면 꺼진 것처럼 보인다)
const int HAND_STOP_CM = 10;  // 손이 이보다 가까우면 팔이 조금씩 움직임 + 진열대 정지
const int HAND_CLEAR_CM = 15; // 이보다 멀어지면 다시 회전
const float OVERHEAT_C = 40.0; // 이보다 뜨거우면 밝기 절반

// 센서 값이 이 범위 밖이면 고장 (선 빠짐 · 잘못된 값) 으로 보고 쓰지 않는다
const int CDS_ADC_LOW = 5;     // 조도센서 : 모든 값이 이보다 작으면 선 빠짐 (A3 가 10kΩ 로 GND 에 붙음)
const int CDS_ADC_HIGH = 1018; // 조도센서 : 이보다 크면 포화 (센서 쪽 단락, 너무 밝음)
const int CAL_MIN_GAP = 10;    // 흰색 보정 : 흰색 - 검정이 이보다 작으면 실패
const float DHT_T_MIN = -40.0, DHT_T_MAX = 80.0; // DHT22 측정 범위 (데이터시트) 밖이면 읽기 실패로

// =============================================================
//  3. 보정 기준값  (PC 의 "보정 값" 칸을 보고 옮겨 적는다)
// =============================================================
// 검정 = 원뿔 통을 씌운 빈 받침대, 흰색 = 흰 종이.  R, G, B 순서
const int BLACK_REF[3] = {669, 582, 510};   // 2026-12-14 측정 (차광 슬리브 + 원뿔 차광통)
const int WHITE_REF[3] = {901, 877, 856};

int black_ref[3], white_ref[3]; // 실제로 쓰는 값 (SW3 로 다시 재면 바뀐다)
bool cal_new = false;           // 다시 쟀다 -> 위에 옮겨 적어야 한다

// =============================================================
//  4. UART 보내기                                (4 · 5차시)
// =============================================================
void send_packet(byte cmd, const byte *payload, byte len) {
  byte checksum = cmd + len;

  Serial.write(STX);
  Serial.write(cmd);
  Serial.write(len);
  for (byte i = 0; i < len; i++) {
    Serial.write(payload[i]);
    checksum += payload[i];
  }
  Serial.write(checksum);
  Serial.write(ETX);
}

void send_ack(byte cmd) {
  send_packet(cmd | ACK_FLAG, NULL, 0);
}

void send_error(byte code) {
  send_packet(CMD_ERROR, &code, 1);
}

void send_event(byte code) {
  send_packet(RSP_EVENT, &code, 1);
}

// =============================================================
//  5. 스위치 : 채터링 제거 (12차시) · 진열대 버튼 : 외부 인터럽트 (2차시)
// =============================================================
bool sw_last[3] = {HIGH, HIGH, HIGH};   // 지난번에 읽은 값
bool sw_stable[3] = {HIGH, HIGH, HIGH}; // 채터링을 걸러낸 값
unsigned long sw_changed[3];            // 값이 바뀐 시각

// 방금 눌린 스위치를 비트로 돌려준다.  bit0 SW1, bit1 SW2, bit2 SW3
byte read_switches() {
  byte pressed = 0;
  for (int i = 0; i < 3; i++) {
    bool sw = digitalRead(SW_PIN[i]);

    if (sw != sw_last[i]) { // 값이 바뀌면 시각을 다시 기록
      sw_last[i] = sw;
      sw_changed[i] = millis();
    }
    // 20ms 동안 같은 값이면 진짜로 바뀐 것
    if (sw != sw_stable[i] && millis() - sw_changed[i] >= 20) {
      sw_stable[i] = sw;
      if (sw == LOW) { // 누른 순간
        pressed |= (1 << i);
      }
    }
  }
  return pressed;
}

// 진열대 버튼 : 외부 인터럽트 INT1 (D3, 누르는 순간 = 하강 엣지)          (2차시)
// ISR 은 짧게 : 눌렸다는 표시만 남기고, 진열대를 켜고 끄는 일은 loop() 의 handle_switches() 가 한다.
// 채터링 : 받아들인 뒤 250ms 안에 또 들어오는 엣지는 버린다.
// NeoPixel · DHT22 가 인터럽트를 잠깐 꺼도, 그동안 들어온 엣지는 플래그에 남아 있다가 켜지면 바로 실행된다.
volatile bool table_pressed = false;     // ISR 이 쓰고 loop 가 읽으므로 volatile
volatile unsigned long table_isr_ms = 0;

ISR(INT1_vect) {
  unsigned long now = millis(); // ISR 안에서 millis() 는 읽기만 (늘어나지 않음)
  if (now - table_isr_ms >= 250) {
    table_pressed = true;
    table_isr_ms = now;
  }
}

// 눌렸으면 true 를 돌려주고 표시를 지운다 (읽고 지우는 사이에 ISR 이 끼지 않게)
bool table_button() {
  noInterrupts();
  bool p = table_pressed;
  table_pressed = false;
  interrupts();
  return p;
}

// =============================================================
//  6. 서보 2개 : Servo 라이브러리                    (10차시)
// =============================================================
// 팔 서보 : 머리 무게를 버텨야 하므로 신호를 계속 낸다 (끊으면 힘이 빠져 머리가 내려간다).
// 조도센서 서보 : 가벼우므로 0.6초 동안 안 바뀌면 신호를 끊는다 (detach).
// NeoPixel 전송 · DHT22 읽기가 인터럽트를 잠깐 꺼서 서보 펄스를 흔들기 때문에,
// 서보가 움직이는 0.6초 동안은 이 둘을 쉰다.
unsigned long servo_moved = 0;

void servo_move(Servo &s, int pin, int angle) {
  if (!s.attached()) {
    s.attach(pin, 500, 2400); // 0도 = 500us, 180도 = 2400us (10차시)
  }
  s.write(angle);
  servo_moved = millis();
}

// 팔 : 켤 때는 측정 각도로 내려와 있다.  ARM_MIN ~ ARM_MAX 밖은 잘라낸다
// arm_pos 는 소수까지 (실제 위치), arm_angle 은 반올림한 정수 (STATUS · 판단용)
float arm_pos = ARM_MEASURE;
int arm_angle = ARM_MEASURE;

void arm_set(float deg) {
  arm_pos = constrain(deg, ARM_MIN, ARM_MAX);
  arm_angle = (int)(arm_pos + 0.5);
  if (!servo_arm.attached()) {
    servo_arm.attach(SERVO_ARM_PIN, SERVO_MIN_US, SERVO_MAX_US);
  }
  servo_arm.writeMicroseconds(SERVO_MIN_US + (int)(arm_pos * (SERVO_MAX_US - SERVO_MIN_US) / 180.0 + 0.5));
  servo_moved = millis();
}

void arm_move(int angle) {
  arm_set(angle);
}

// PC 수동 모드 : 켜지면 모터 3개 모두 PC 명령으로만 움직인다.
// 초음파(팔 올림 · 내림, 손 정지)는 모터를 건드리지 않는다.  진열대는 PC 가 정한 속도로만.
bool manual = false;
byte table_cmd = 0; // 수동 진열대 속도 (0 = 멈춤)
int cds_angle = CDS_UP;

// 측정 자세로 들어가고 나올 때 : 20ms 마다 조금씩 (머리 · 슬리브가 흔들리지 않게)
// 출발 · 도착 ARM_EASE_DEG 도는 속도를 30% 까지 줄여 천천히 출발해서 천천히 멈춘다
void arm_sweep(int target) {
  target = constrain(target, ARM_MIN, ARM_MAX);
  float start = arm_pos;
  while (abs(target - arm_pos) > 0.01) {
    float edge = min(abs(arm_pos - start), abs(target - arm_pos)); // 가까운 끝까지 남은 각도
    float speed = (target > start ? ARM_DOWN_DPS : ARM_UP_DPS) * (edge < ARM_EASE_DEG ? 0.3 + 0.7 * edge / ARM_EASE_DEG : 1.0);
    float step = min(speed * ARM_FRAME_MS / 1000.0, abs(target - arm_pos));
    arm_set(arm_pos + (target > arm_pos ? step : -step));
    delay(ARM_FRAME_MS);
  }
  arm_set(target);
}

void manual_off() {
  manual = false;
}

// 서보가 아직 움직이는 중 (마지막 명령 뒤 0.6초)
bool servo_busy() {
  return millis() - servo_moved < 600;
}

// NeoPixel 전송 (약 0.7ms) · DHT22 읽기 (약 5ms) 는 인터럽트를 꺼서, 그때 서보 펄스가 나가면
// 펄스가 길어져 서보가 확 돈다 (가변저항을 돌려 링을 다시 켤 때마다).
// Servo 라이브러리는 20ms 마다 Timer1 (TCNT1, 0.5us 단위) 을 0 으로 되돌리고 앞쪽 약 5ms 안에
// 펄스 2개를 낸다 -> 펄스가 다 끝난 6 ~ 8ms 지점에서 시작하면 다음 펄스 (20ms) 전에 끝난다.
void wait_servo_gap() {
  if (!servo_arm.attached() && !servo_cds.attached()) {
    return;
  }
  unsigned long start = micros();
  while (micros() - start < 25000) { // 한 프레임 (20ms) 안에 반드시 온다
    noInterrupts(); // 16비트 레지스터를 한 번에 읽기
    unsigned int t = TCNT1;
    interrupts();
    if (t > 12000 && t < 16000) { // 6 ~ 8ms
      return;
    }
  }
}

void servo_rest() {
  if (!servo_busy() && servo_cds.attached()) {
    servo_cds.detach(); // 팔은 끊지 않는다
  }
}

// 서보가 자리를 잡을 때까지 기다림 (동작을 하나씩 나눠 보이게)
void servo_wait() {
  while (servo_busy()) {
    servo_rest();
  }
}

// =============================================================
//  7. 부저 : tone()                                (6차시)
// =============================================================
const unsigned int SOUND_OK = 1047;  // 성공 (높은 도)
const unsigned int SOUND_STEP = 784; // 팔 올림 · 내림 (솔)
const unsigned int SOUND_FAIL = 220; // 실패 · 경고 (낮은 라)

unsigned long sound_end = 0;

void play(unsigned int freq, unsigned int ms) {
  tone(BUZZER_PIN, freq, ms); // ms 뒤 저절로 꺼진다
  sound_end = millis() + ms;
}

// =============================================================
//  8. 무드등 + LED                                   (7차시)
// =============================================================
byte target[4] = {0, 0, 0, 120}; // 무드등 색 R G B W
byte bright = 200;               // 무드등 밝기 (가변저항, PC 도 바꿀 수 있다)
bool overheat = false;
bool lamp_changed = true;        // 색이나 밝기가 바뀌어 링을 다시 켜야 함
byte led_level = 0;              // LED 밝기 = 원색에 가까운 정도

// 무드등 색을 정하고, 원색에 가까운 정도(채도)를 LED 밝기로
// 채도 = (가장 큰 값 - 가장 작은 값) / 가장 큰 값.  빨강 = 1, 흰색 = 0
void set_lamp(const byte c[4]) {
  for (byte i = 0; i < 4; i++) {
    target[i] = c[i];
  }
  byte mx = max(c[0], max(c[1], c[2]));
  byte mn = min(c[0], min(c[1], c[2]));
  led_level = (mx == 0) ? 0 : (long)(mx - mn) * 255 / mx;
  lamp_changed = true;
}

// 가변저항 -> 무드등 밝기 0 ~ 255.  값이 8 넘게 바뀔 때만 따른다
// (ADC 잡음으로 링을 계속 다시 켜지 않게, PC 로 정한 밝기는 가변저항을 돌리기 전까지 유지)
int last_pot = -100;

void pot_update() {
  int adc = analogRead(POT_PIN);
  if (abs(adc - last_pot) > 8) {
    last_pot = adc;
    bright = map(adc, 0, 1023, 0, 255);
    lamp_changed = true;
  }
}

// 바뀌었을 때만 링을 다시 켠다 (서보가 움직이는 동안은 기다림)
void lamp_update() {
  if (!lamp_changed || servo_busy()) {
    return;
  }
  int level = overheat ? bright / 2 : bright;
  for (int i = 0; i < RING_COUNT; i++) {
    ring.setPixelColor(i, ring.Color(target[0] * level / 255, target[1] * level / 255,
                                     target[2] * level / 255, target[3] * level / 255));
  }
  wait_servo_gap();
  ring.show();
  lamp_changed = false;
}

// LED : 평소엔 채도만큼 밝게, 경보(과열 · 손)면 깜빡임
void led_update(bool alarm) {
  byte level = led_level;
  if (alarm) {
    level = ((millis() / 250) % 2) ? 255 : 0;
  }
  analogWrite(LED_PIN, 255 - level); // Active Low
}

// =============================================================
//  9. 색 재기                         (5차시 ADC + 7차시 NeoPixel)
// =============================================================
// 조도센서는 밝기만 안다 -> 링을 끔 / 빨강 / 초록 / 파랑 으로 바꿔 가며 잰다.
int read_cds() {
  long total = 0;
  for (int i = 0; i < 8; i++) {
    total += analogRead(CDS_PIN);
  }
  return total / 8;
}

void ring_fill(byte r, byte g, byte b) {
  for (int i = 0; i < RING_COUNT; i++) {
    ring.setPixelColor(i, ring.Color(r, g, b, 0));
  }
  wait_servo_gap();
  ring.show();
}

// 끔 -> R -> 끔 -> G -> 끔 -> B -> 끔.  각 색 값에서 앞뒤 "끔" 의 평균(주변광)을 뺀다
// 읽은 값 7개가 모두 CDS_ADC_LOW 미만이거나 하나라도 CDS_ADC_HIGH 초과면 false (센서 이상)
bool cds_ok(int v, int &hi) {
  hi = max(hi, v);
  return v <= CDS_ADC_HIGH;
}

bool measure(int out[3]) {
  while (servo_busy()) { // 서보가 자리를 잡을 때까지
    servo_rest();
  }

  int off[4];
  int hi = 0;    // 읽은 값 중 가장 큰 값
  bool ok = true;
  ring_fill(0, 0, 0);
  delay(SETTLE_MS);
  off[0] = read_cds();
  ok &= cds_ok(off[0], hi);

  for (byte c = 0; c < 3; c++) {
    ring_fill(c == 0 ? MEASURE_LEVEL : 0, c == 1 ? MEASURE_LEVEL : 0, c == 2 ? MEASURE_LEVEL : 0);
    delay(SETTLE_MS);
    int lit = read_cds();
    ok &= cds_ok(lit, hi);

    ring_fill(0, 0, 0);
    delay(SETTLE_MS);
    off[c + 1] = read_cds();
    ok &= cds_ok(off[c + 1], hi);

    out[c] = max(lit - (off[c] + off[c + 1]) / 2, 0);
  }
  lamp_changed = true; // 측정이 끝나면 무드등을 다시 켠다
  return ok && hi >= CDS_ADC_LOW;
}

// 잰 값 -> 무드등 색.  물체가 없으면 false  (테스트 코드와 같은 방법)
//   1. 검정 = 0, 흰색 = 1 로 맞춘다
//   2. 감마 : 0 ~ 1 값을 COLOR_GAMMA 제곱 (큰 값은 조금, 작은 값은 많이 줄어 가운데 색이 낮아진다)
//   3. 색 보정 : 세 색이 골고루 섞일수록 흰빛이 되어 색이 흐려진다
//      -> 가장 작은 색을 (그 값 x SAT_CUT) 만큼 내리고, 내린 만큼 가장 큰 색만 올린다 (가운데 색은 그대로, 1 을 넘지 않게)
//      세 값이 거의 같으면 (흰색 · 회색) 빼면 꺼져 버리므로 W LED 로 켠다
//   4. 255 로 늘리지 않는다.  전체 밝기는 bright (가변저항) 로
bool to_color(const int raw[3], byte rgbw[4]) {
  float n[3];
  for (byte c = 0; c < 3; c++) {
    int span = max(white_ref[c] - black_ref[c], 1);
    n[c] = constrain((float)(raw[c] - black_ref[c]) / span, 0.0, 1.0);
  }

  if (n[0] + n[1] + n[2] < EMPTY_TOTAL) {
    return false;
  }
  float lo = min(n[0], min(n[1], n[2]));
  float hi = max(n[0], max(n[1], n[2]));
  if (hi - lo < GRAY_DIFF) { // 흰색 · 회색 : W 만
    rgbw[0] = rgbw[1] = rgbw[2] = 0;
    rgbw[3] = (n[0] + n[1] + n[2]) / 3 * 255;
    return true;
  }
  for (byte c = 0; c < 3; c++) { // 감마
    n[c] = pow(n[c], COLOR_GAMMA);
  }
  lo = min(n[0], min(n[1], n[2]));
  byte i_lo = 0, i_hi = 0; // 가장 작은 색, 가장 큰 색의 번호
  for (byte c = 1; c < 3; c++) {
    if (n[c] < n[i_lo]) {
      i_lo = c;
    }
    if (n[c] > n[i_hi]) {
      i_hi = c;
    }
  }
  float d = SAT_CUT * lo;
  n[i_lo] -= d;
  n[i_hi] = min(n[i_hi] + d, 1.0);
  for (byte c = 0; c < 3; c++) {
    rgbw[c] = n[c] * 255;
  }
  rgbw[3] = 0;
  return true;
}

// =============================================================
//  10. 초음파 : 손을 대고 있는 동안 팔이 조금씩 움직임 · 진열대 정지 (9차시)
// =============================================================
int distance = 999; // 마지막 거리 cm (999 = 없음)
bool hand_stop = false;
unsigned long last_sonar = 0;
int arm_dir = -1; // 손을 대면 팔이 움직일 방향 (-1 = 올림, +1 = 내림).  켤 때 65도 -> 올림부터

int read_distance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long t = pulseInLong(ECHO_PIN, HIGH, 150 * 58UL); // 150cm 까지
  return (t == 0) ? 999 : t / 58;
}

void sonar_update() {
  if (millis() - last_sonar < 100) { // 측정 간격 60ms 이상
    return;
  }
  last_sonar = millis();
  distance = read_distance();

  // PC 수동 모드 : 거리만 재서 PC 에 알려 주고, 모터는 건드리지 않는다
  if (manual) {
    hand_stop = false;
    return;
  }

  // 손이 10cm 안에 있는 동안 : 진열대 정지 + 팔이 움직임 (arm_hand_update 가 20ms 마다 조금씩)
  // 손을 떼면 (15cm 밖) 그 각도에서 멈추고, 다음에 손을 대면 반대로 움직인다
  if (distance < HAND_STOP_CM) {
    if (!hand_stop) { // 손이 들어온 순간
      hand_stop = true;
      send_event(EVT_HAND_STOP);
      play(SOUND_STEP, 120);
      if (arm_angle <= ARM_MIN) { // 끝에 있으면 반대쪽으로
        arm_dir = 1;
      } else if (arm_angle >= ARM_MAX) {
        arm_dir = -1;
      }
    }
  } else if (hand_stop && distance >= HAND_CLEAR_CM) { // 손을 뗀 순간
    hand_stop = false;
    arm_dir = -arm_dir; // 다음에는 반대 방향
    send_event(EVT_HAND_CLEAR);
  }
}

// 손을 대고 있는 동안 팔을 20ms 마다 조금씩 (초당 ARM_HAND_DPS 도, 한 번에 약 0.4도)
// 초음파 (100ms) 와 따로 돌려, 서보 펄스마다 위치가 조금씩 바뀌게 한다
unsigned long last_arm_step = 0;

void arm_hand_update() {
  if (manual || !hand_stop || millis() - last_arm_step < ARM_FRAME_MS) {
    return;
  }
  last_arm_step = millis();
  float next = constrain(arm_pos + arm_dir * ARM_HAND_DPS * ARM_FRAME_MS / 1000.0, ARM_MIN, ARM_MAX);
  if (next != arm_pos) {
    arm_set(next);
    if (next == ARM_MIN) {
      send_event(EVT_ARM_UP); // 끝까지 올라감
    } else if (next == ARM_MAX) {
      send_event(EVT_ARM_DOWN); // 65도까지 내려옴
    }
  }
}

// =============================================================
//  11. 진열대 : 릴레이 + TB6612                  (11 · 12차시)
// =============================================================
bool turning = false; // 진열대가 도는 중 (= 릴레이 ON)
bool table_on = true; // 진열대 버튼 (D3) 으로 켬 / 끔.  켤 때는 켜짐
byte duty = 0;        // 지금 속도 0 ~ 255

void motor_forward(byte d) {
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(AIN1_PIN, HIGH);
  analogWrite(PWMA_PIN, d);
}

void motor_stop() { // AIN1 L, AIN2 L : 관성으로 멈춤
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  analogWrite(PWMA_PIN, 255);
}

void motor_brake() { // AIN1 H, AIN2 H : 빨리 멈춤
  digitalWrite(AIN1_PIN, HIGH);
  digitalWrite(AIN2_PIN, HIGH);
  analogWrite(PWMA_PIN, 255);
}

// 켤 때 : 릴레이(모터 전원) 먼저 붙이고 모터 출발
void turntable_on() {
  digitalWrite(RELAY_PIN, RELAY_ON);
  delay(100); // 릴레이가 붙을 시간 (최대 10ms) + 여유
  motor_forward(duty);
  turning = true;
}

// 끌 때 : 모터 먼저 멈추고, 전류가 없어진 뒤 릴레이를 뗀다 (접점 불꽃 방지, 12차시)
void turntable_off() {
  if (hand_stop) {
    motor_brake(); // 손 -> 빨리 멈춤
  } else {
    motor_stop();
  }
  delay(500);
  digitalWrite(RELAY_PIN, RELAY_OFF);
  turning = false;
}

void turntable_update() {
  // 평소 : 진열대 버튼이 켜짐이면 TABLE_DUTY 로 돈다.  PC 수동 : PC 가 정한 속도 (0 = 멈춤)
  bool on;
  if (manual) {
    duty = table_cmd;
    on = table_cmd > 0;
  } else {
    duty = TABLE_DUTY;
    on = table_on;
  }
  // 손 정지는 자동일 때만 (수동이면 hand_stop 이 늘 false).  측정 중에는 pose_measure 가 멈춘다
  bool want = on && !hand_stop;

  if (want && !turning) {
    turntable_on();
  } else if (!want && turning) {
    turntable_off();
  } else if (turning) {
    analogWrite(PWMA_PIN, duty);
  }
}

// =============================================================
//  12. 측정 순서 : (팔이 65도가 아니면 내림) -> 재기 -> 팔 끝까지 올림
// =============================================================
// 조도센서 슬라이더를 1도씩 천천히
void cds_sweep(int target) {
  while (cds_angle != target) {
    cds_angle += (target > cds_angle) ? 1 : -1;
    servo_move(servo_cds, SERVO_CDS_PIN, cds_angle);
    delay(CDS_SWEEP_MS);
  }
}

// 빛을 막는 자세 : 진열대 멈춤, 조도센서 내림, 팔이 65도가 아닐 때만 65도로
void pose_measure() {
  manual_off(); // 측정 자세는 정해진 각도로
  if (turning) {
    turntable_off();
  }
  if (arm_angle != ARM_MEASURE) { // 1) 팔 먼저
    arm_sweep(ARM_MEASURE);
    send_event(EVT_ARM_DOWN);
    servo_wait();
    delay(ARM_SETTLE_MS); // 머리가 흔들림을 멈출 때까지
  }
  cds_sweep(CDS_DOWN); // 2) 그다음 조도센서
  servo_wait();
}

// 측정이 끝나면 팔을 끝까지 올리고 조도센서도 링 높이로
void pose_end() {
  arm_sweep(ARM_UP); // 1) 팔 먼저
  send_event(EVT_ARM_UP);
  servo_wait();
  cds_sweep(CDS_UP); // 2) 그다음 조도센서
}

// 재서 무드등을 그 색으로.  PC 로 RESULT (물체가 없으면 ERROR 8, 조도센서 이상이면 ERROR 9)
void copy_color() {
  int raw[3];
  byte rgbw[4];

  pose_measure();
  bool ok = measure(raw);
  pose_end();

  if (!ok) { // 무드등 색은 그대로
    send_error(ERR_SENSOR);
    play(SOUND_FAIL, 400);
    return;
  }

  if (!to_color(raw, rgbw)) {
    send_error(ERR_NO_OBJECT);
    play(SOUND_FAIL, 400);
    return;
  }

  byte d[RESULT_LEN];
  for (byte c = 0; c < 3; c++) {
    d[c * 2] = raw[c] >> 8;
    d[c * 2 + 1] = raw[c] & 0xFF;
  }
  for (byte i = 0; i < 4; i++) {
    d[6 + i] = rgbw[i];
  }
  send_packet(RSP_RESULT, d, RESULT_LEN);

  set_lamp(rgbw);
  play(SOUND_OK, 150);
}

// ── 보정 : 잰 값을 PC 로 보내 "3. 보정 기준값" 에 옮겨 적는다 ──
void calibrate(byte kind) { // 0 : 빈 받침대 (검정), 1 : 흰 종이 (흰색)
  int v[3];
  pose_measure();
  bool ok = measure(v);
  pose_end();

  if (!ok) { // 조도센서 이상 : 보정 값을 바꾸지 않는다
    send_error(ERR_SENSOR);
    send_event(EVT_CAL_FAIL);
    play(SOUND_FAIL, 400);
    return;
  }

  byte d[CAL_LEN] = {kind};
  for (byte c = 0; c < 3; c++) {
    d[1 + c * 2] = v[c] >> 8;
    d[2 + c * 2] = v[c] & 0xFF;
  }
  send_packet(RSP_CAL, d, CAL_LEN);

  // 흰색은 검정보다 CAL_MIN_GAP 이상 밝아야 한다 (아니면 종이가 없거나 빛이 샘)
  // 검정은 따로 막지 않는다 : 차광통을 바꾸면 검정이 옛 흰색보다 밝아질 수 있어, 막으면 다시 보정할 수 없다
  // (그동안 흰색 - 검정이 0 이하여도 to_color 의 span 은 1 이상이라 0 으로 나누지 않는다)
  if (kind == 1) {
    for (byte c = 0; c < 3; c++) {
      if (v[c] - black_ref[c] < CAL_MIN_GAP) {
        send_event(EVT_CAL_FAIL);
        play(SOUND_FAIL, 400);
        return;
      }
    }
  }

  for (byte c = 0; c < 3; c++) {
    if (kind == 0) {
      black_ref[c] = v[c];
    } else {
      white_ref[c] = v[c];
    }
  }
  cal_new = true;
  send_event(EVT_CAL_OK);
  play(SOUND_OK, 150);
}

// =============================================================
//  13. 온습도 : 과열이면 밝기 절반                    (8차시)
// =============================================================
float temp_c = NAN, humi = NAN;
unsigned long last_dht = 0;

void dht_update() {
  // 읽는 5ms 동안 인터럽트가 꺼진다 -> 서보 · 부저가 쉴 때, 5초에 한 번
  if (millis() - last_dht < 5000 || servo_busy() || millis() < sound_end) {
    return;
  }
  last_dht = millis();

  wait_servo_gap();
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h) || t < DHT_T_MIN || t > DHT_T_MAX || h < 0 || h > 100) {
    return; // 읽기 실패 · 범위 밖 : 지난 값 유지
  }
  temp_c = t;
  humi = h;

  bool hot = t > OVERHEAT_C;
  if (hot && !overheat) {
    send_event(EVT_OVERHEAT);
  }
  if (hot != overheat) {
    overheat = hot;
    lamp_changed = true;
  }
}

// =============================================================
//  14. UART 받기 + 명령 실행                          (5차시)
// =============================================================
// 1초마다 보내는 상태 (15바이트, docs/protocol.md 의 표)
void send_status() {
  byte d[STATUS_LEN];
  int t10 = isnan(temp_c) ? (int)0x8000 : (int)(temp_c * 10);
  unsigned int cm = (distance >= 999) ? 0xFFFF : distance;

  d[0] = t10 >> 8;
  d[1] = t10 & 0xFF;
  d[2] = isnan(humi) ? 255 : (byte)humi;
  d[3] = cm >> 8;
  d[4] = cm & 0xFF;
  d[5] = (hand_stop ? FLAG_HAND : 0) | (overheat ? FLAG_OVERHEAT : 0) | (turning ? FLAG_RELAY : 0) |
         (cal_new ? FLAG_CAL_NEW : 0) |
         (manual ? FLAG_MANUAL : 0) | (table_on ? 0 : FLAG_TABLE_OFF);
  d[6] = 0; // 예약 (예전 단계 값)
  d[7] = arm_angle;
  d[8] = turning ? duty : 0;
  d[9] = bright;
  for (byte i = 0; i < 4; i++) {
    d[10 + i] = target[i];
  }
  d[14] = cds_angle;
  send_packet(RSP_STATUS, d, STATUS_LEN);
}

// ── 받기 : 상태 기계 (FSM) ──
enum { WAIT_STX, GET_CMD, GET_LEN, GET_DATA, GET_SUM, WAIT_ETX };
byte state = WAIT_STX;

byte command = 0;
byte data_len = 0;
byte data_idx = 0;
byte data[MAX_DATA];
byte sum = 0; // 받으면서 직접 더하는 체크섬
bool ready = false;
unsigned long last_rx = 0;

void rx_decode() {
  if (state != WAIT_STX && millis() - last_rx > RX_TIMEOUT) { // 잘린 패킷
    send_error(ERR_TIMEOUT);
    state = WAIT_STX;
  }

  while (Serial.available() > 0 && !ready) {
    byte c = Serial.read();
    last_rx = millis();

    if (state == WAIT_STX) {
      if (c == STX) {
        state = GET_CMD;
      }
    } else if (state == GET_CMD) {
      command = c;
      sum = c;
      state = GET_LEN;
    } else if (state == GET_LEN) {
      data_len = c;
      data_idx = 0;
      sum += c;
      if (data_len > MAX_DATA) {
        send_error(ERR_LEN);
        state = WAIT_STX;
      } else {
        state = (data_len == 0) ? GET_SUM : GET_DATA;
      }
    } else if (state == GET_DATA) {
      data[data_idx++] = c; // STX, ETX 와 같은 값이어도 자료 (LEN 으로 끝을 안다)
      sum += c;
      if (data_idx == data_len) {
        state = GET_SUM;
      }
    } else if (state == GET_SUM) {
      if (c == sum) {
        state = WAIT_ETX;
      } else {
        send_error(ERR_SUM);
        state = WAIT_STX;
      }
    } else { // WAIT_ETX
      if (c == ETX) {
        ready = true;
      } else {
        send_error(ERR_ETX);
      }
      state = WAIT_STX;
    }
  }
}

// ── 명령 실행 ──
// LEN 이 명령에 맞는지 먼저 본다
bool check(byte len) {
  if (data_len != len) {
    send_error(ERR_DATA_LEN);
    return false;
  }
  return true;
}

// 모터 명령을 처음 받으면 수동 모드로.  진열대는 PC 가 돌리라고 할 때까지 멈춘다
void manual_on() {
  if (!manual) {
    manual = true;
    table_cmd = 0;
    if (hand_stop) {
      hand_stop = false;
      send_event(EVT_HAND_CLEAR);
    }
  }
}

void run_command() {
  switch (command) {
  case CMD_PING:
    if (check(0)) {
      send_ack(command);
    }
    break;

  case CMD_MEASURE: // 응답을 먼저 보내고 측정 (팔이 65도가 아니면 내림 -> 재기 -> 팔 올림, 약 7초)
    if (check(0)) {
      send_ack(command);
      copy_color();
    }
    break;

  case CMD_CALIBRATE: // DATA 0 검정 (빈 받침대) / 1 흰색 (흰 종이), 측정과 같은 순서
    if (!check(1)) {
      break;
    }
    if (data[0] > 1) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(command);
    calibrate(data[0]);
    break;

  case CMD_SET_COLOR:
    if (check(4)) {
      send_ack(command);
      set_lamp(data);
    }
    break;

  case CMD_SET_BRIGHT:
    if (!check(1)) {
      break;
    }
    if (data[0] < BRIGHT_MIN) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(command);
    bright = data[0];
    lamp_changed = true;
    break;

  // ── 모터 수동 조작 : 기구가 다치지 않게 "2. 설정값" 의 각도 범위 안에서만 ──
  case CMD_SET_ARM:
    if (!check(1)) {
      break;
    }
    if (constrain(data[0], ARM_MIN, ARM_MAX) != data[0]) { // 범위 밖
      send_error(ERR_VALUE);
      break;
    }
    send_ack(command);
    manual_on();
    arm_move(data[0]);
    break;

  case CMD_SET_CDS:
    if (!check(1)) {
      break;
    }
    if (data[0] < min(CDS_UP, CDS_DOWN) || data[0] > max(CDS_UP, CDS_DOWN)) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(command);
    manual_on();
    cds_angle = data[0];
    servo_move(servo_cds, SERVO_CDS_PIN, cds_angle);
    break;

  case CMD_SET_TABLE: // 0 = 멈춤, TABLE_MIN (90) ~ 255 = 속도
    if (!check(1)) {
      break;
    }
    if (data[0] != 0 && data[0] < TABLE_MIN) {
      send_error(ERR_VALUE);
      break;
    }
    send_ack(command);
    manual_on();
    table_cmd = data[0];
    break;

  case CMD_MANUAL: // 수동 모드 켬 : 모터 3개를 PC 로만 (진열대는 SET_TABLE 전까지 멈춤)
    if (check(0)) {
      send_ack(command);
      manual_on();
    }
    break;

  case CMD_AUTO: // 수동을 풀고 조도센서는 링 높이로 (팔은 그 자리, 손을 대면 바뀐다)
    if (check(0)) {
      send_ack(command);
      manual_off();
      cds_angle = CDS_UP;
      servo_move(servo_cds, SERVO_CDS_PIN, cds_angle);
    }
    break;

  default:
    send_error(ERR_CMD);
  }
}

// =============================================================
//  15. 스위치 처리, setup / loop
// =============================================================
void handle_switches() {
  byte pressed = read_switches();

  if (pressed & 0x01) { // SW1 : 측정
    send_event(EVT_SW1);
    copy_color();
  }
  if (pressed & 0x02) { // SW2 : 흰 기준 측정 (흰 종이)
    send_event(EVT_SW2);
    calibrate(1);
  }
  if (pressed & 0x04) { // SW3 : 빈 받침대 측정 (검정)
    send_event(EVT_SW3);
    calibrate(0);
  }
  if (table_button() && !manual) { // 진열대 버튼 (인터럽트) : 켬 <-> 끔 (PC 수동 모드에서는 무시)
    table_on = !table_on;
    send_event(table_on ? EVT_TABLE_ON : EVT_TABLE_OFF);
    play(SOUND_STEP, 120);
  }
}

void setup() {
  Serial.begin(9600); // 8N1

  digitalWrite(RELAY_PIN, RELAY_OFF); // 출력으로 바꾸기 전에 꺼진 값부터 (12차시)
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(PWMA_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // Active Low : 꺼짐
  pinMode(LED_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  for (int i = 0; i < 3; i++) {
    pinMode(SW_PIN[i], INPUT_PULLUP);
  }
  pinMode(TABLE_BTN_PIN, INPUT_PULLUP);
  // INT1 : EICRA 의 ISC11 = 1, ISC10 = 0 -> 하강 엣지.  EIFR 로 남은 플래그를 지우고 EIMSK 로 허용
  EICRA = (EICRA & ~((1 << ISC11) | (1 << ISC10))) | (1 << ISC11);
  EIFR = (1 << INTF1); // 플래그는 1 을 써야 지워진다
  EIMSK |= (1 << INT1);

  for (byte c = 0; c < 3; c++) { // 보정 기준값
    black_ref[c] = BLACK_REF[c];
    white_ref[c] = WHITE_REF[c];
  }

  ring.begin();
  dht.begin();
  servo_move(servo_cds, SERVO_CDS_PIN, cds_angle);
  arm_move(arm_angle); // 켤 때는 측정 각도 (내려온 자세)
  set_lamp(target);
}

unsigned long last_status = 0;

void loop() {
  // 1. 입력
  rx_decode();
  if (ready) { // PC 명령
    run_command();
    ready = false;
  }
  handle_switches();
  sonar_update();
  arm_hand_update();
  dht_update();

  // 2. 출력
  pot_update();
  turntable_update();
  servo_rest();
  lamp_update();
  led_update(overheat || hand_stop);

  // 3. PC 로 상태 (1초마다)
  if (millis() - last_status >= 1000) {
    last_status = millis();
    send_status();
  }
}
