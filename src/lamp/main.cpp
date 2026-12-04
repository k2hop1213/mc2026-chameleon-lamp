/*
  기말 프로젝트 - 카멜레온 무드등

  평소 : 스탠드 무드등. 팔은 초음파 앞 손 거리를 따라 움직이고, 아래 진열대가 돈다.
  측정 : 원뿔 차광통을 씌우고 받침대 위 물건의 색을 재서, 무드등을 그 색으로 켠다.

  SW1 짧게 : 평소면 측정 준비 (진열대 멈춤, 팔 측정 각도, 조도센서 8mm 내림)
             준비면 측정 (원뿔 통 · 슬리브를 끼운 뒤, 여러 번 가능)
  SW1 길게 : 복귀 (통 · 슬리브를 뺀 뒤)
  SW2      : 모드  복사한 색 -> 저장한 색 돌려 보기 -> 숨쉬기
  SW3 짧게 : 지금 색 저장 (4칸)
  SW3 길게 : 보정 (준비 단계에서. 1번째 빈 받침대 = 검정, 2번째 흰 종이 = 흰색)
             -> PC 에 나온 값을 아래 "3. 보정 기준값" 에 옮겨 적는다

  핀
    NeoPixel A4   조도센서 A3   가변저항 A1   부저 A2   서보1 A0   서보2 D4
    초음파 Trig A5 / Echo D13   DHT22 D2   LED D5 (Active Low)
    TB6612 PWMA D6, AIN1 D7, AIN2 D8 (STBY -> 5V)   릴레이 IN D9
    SW1 ~ SW3 D10 ~ D12   UART D0, D1

  타이머 (Arduino 함수가 알아서 쓴다)
    Timer0 : millis(), analogWrite D5 (LED) · D6 (모터)
    Timer1 : Servo 라이브러리 (서보 2개)
    Timer2 : tone() (부저)

  구역
     1 ~ 3  핀, 설정값, 보정 기준값
     4      UART 보내기               5  스위치
     6      서보 2개                  7  부저
     8      무드등 + LED              9  온습도
    10      색 측정 · 보정           11  단계 (평소 / 준비) + 팔
    12      초음파                   13  진열대 (릴레이 + TB6612)
    14      UART 받기 + 명령         15  setup / loop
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
const int SETTLE_MS = 1000;     // 색을 바꾸고 읽기까지 (테스트 코드 SW2 로 정한다)
const float EMPTY_TOTAL = 0.15; // 세 값 합이 이보다 작으면 물체 없음
const float GRAY_SAT = 0.15;    // 채도가 이보다 작으면 무채색 (흰 조명)
const float SAT_BOOST = 0.6;    // 연한 반사광을 진하게

const int CDS_UP = 20;      // 서보1 : 조도센서가 링 면 높이
const int CDS_DOWN = 160;   // 서보1 : 링 면 8mm 아래
const int ARM_MEASURE = 90; // 서보2 : 측정 각도 (원뿔 통이 맞물림)
const int ARM_LOW = 100;    // 서보2 : 손 따라가기 범위 (바꾸면 pc/protocol.js 도)
const int ARM_HIGH = 150;

const int PRESENCE_CM = 100; // 사람 감지 거리
const unsigned long ABSENT_MS = 30000;
const int FOLLOW_NEAR_CM = 10; // 손 따라가기 : 10cm -> ARM_LOW, 35cm -> ARM_HIGH
const int FOLLOW_FAR_CM = 35;
const int HAND_STOP_CM = 10;   // 이보다 가까우면 진열대 정지
const int HAND_CLEAR_CM = 15;  // 이보다 멀어지고 1.5초 지나면 다시 회전

const float RECAL_DELTA_C = 3.0; // 켤 때보다 이만큼 온도가 바뀌면 재보정 알림
const float OVERHEAT_C = 40.0;   // 이보다 뜨거우면 밝기 절반

const byte MIN_DUTY = 90;                 // 이보다 낮으면 모터가 출발 못 함 (11차시)
const unsigned long RELAY_HOLD_MS = 3000; // 릴레이는 3초 안에 다시 안 바꾼다 (12차시)

// =============================================================
//  3. 보정 기준값  (PC 의 "보정 값" 칸을 보고 옮겨 적는다)
// =============================================================
// 검정 = 원뿔 통을 씌운 빈 받침대, 흰색 = 흰 종이.  R, G, B 순서
const int BLACK_REF[3] = {30, 30, 30};
const int WHITE_REF[3] = {300, 300, 300};

int black_ref[3], white_ref[3]; // 실제로 쓰는 값 (SW3 길게로 다시 재면 바뀐다)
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
//  5. 스위치 : 채터링 제거 + 짧게 / 길게             (12차시 방식)
// =============================================================
const unsigned long DEBOUNCE_MS = 20; // 이 시간 동안 같은 값이면 진짜로 바뀐 것
const unsigned long LONG_MS = 800;    // 이보다 오래 누르면 길게

bool sw_last[3] = {HIGH, HIGH, HIGH};   // 지난번에 읽은 값
bool sw_stable[3] = {HIGH, HIGH, HIGH}; // 채터링을 걸러낸 값
unsigned long sw_changed[3];            // 값이 바뀐 시각
unsigned long sw_down[3];               // 누른 시각

// 뗀 순간에 누른 시간을 보고 짧게 / 길게를 정한다.  bit0 SW1, bit1 SW2, bit2 SW3
void read_switches(byte &shorts, byte &longs) {
  shorts = 0;
  longs = 0;
  for (int i = 0; i < 3; i++) {
    bool sw = digitalRead(SW_PIN[i]);

    if (sw != sw_last[i]) {
      sw_last[i] = sw;
      sw_changed[i] = millis();
    }
    if (sw != sw_stable[i] && millis() - sw_changed[i] >= DEBOUNCE_MS) {
      sw_stable[i] = sw;
      if (sw == LOW) { // 눌림
        sw_down[i] = millis();
      } else if (millis() - sw_down[i] >= LONG_MS) { // 뗌
        longs |= (1 << i);
      } else {
        shorts |= (1 << i);
      }
    }
  }
}

// =============================================================
//  6. 서보 2개 : Servo 라이브러리                    (10차시)
// =============================================================
// 움직일 때만 신호를 내고 (attach), 0.6초 동안 안 바뀌면 끊는다 (detach).
// NeoPixel 전송 · DHT22 읽기는 인터럽트를 잠깐 꺼서 서보 펄스를 흔드므로
// 서보가 신호를 받는 동안에는 이 둘을 쉰다 (servo_busy).
unsigned long servo_moved = 0;

void servo_move(Servo &s, int pin, int angle) {
  if (!s.attached()) {
    s.attach(pin, 500, 2400); // 0도 = 500us, 180도 = 2400us (10차시)
  }
  s.write(angle);
  servo_moved = millis();
}

bool servo_busy() {
  return servo_cds.attached() || servo_arm.attached();
}

void servo_rest() {
  if (servo_busy() && millis() - servo_moved > 600) {
    servo_cds.detach();
    servo_arm.detach();
  }
}

// =============================================================
//  7. 부저 : tone()                                (6차시)
// =============================================================
unsigned long sound_end = 0;

void play(unsigned int freq, unsigned int ms) {
  tone(BUZZER_PIN, freq, ms); // ms 뒤 저절로 꺼진다
  sound_end = millis() + ms;
}

bool sound_playing() {
  return millis() < sound_end;
}

// =============================================================
//  8. 무드등 + LED                                   (7차시)
// =============================================================
enum { MODE_COPY, MODE_PALETTE, MODE_BREATH, MODE_COUNT };
byte mode = MODE_COPY;

byte target[4] = {0, 0, 0, 120}; // 바뀌어 갈 색 R G B W
byte copied[4] = {0, 0, 0, 120}; // 마지막으로 복사한 색
float shown[4] = {0, 0, 0, 0};   // 지금 보이는 색 (조금씩 target 으로)

byte slots[4][4]; // 저장한 색 4칸
byte slot_used = 0, slot_next = 0, slot_show = 0;

byte bright = 200;  // 무드등 밝기 (PC 가 바꾼다)
byte led_level = 0; // LED 밝기 = 원색에 가까운 정도
float fade = 0;     // 0 꺼짐 ~ 1 켜짐 (사람이 오가면 천천히)
bool overheat = false;
unsigned long last_frame = 0, last_slot = 0;

// 채도 = (가장 큰 값 - 가장 작은 값) / 가장 큰 값.  빨강 = 1, 흰색 = 0
void set_target(const byte c[4]) {
  for (byte i = 0; i < 4; i++) {
    target[i] = c[i];
  }
  byte mx = max(c[0], max(c[1], c[2]));
  byte mn = min(c[0], min(c[1], c[2]));
  led_level = (mx == 0) ? 0 : (long)(mx - mn) * 255 / mx;
}

void set_mode(byte m) {
  mode = m;
  if (mode != MODE_PALETTE || slot_used == 0) {
    set_target(copied);
  }
  last_slot = 0;
  play(880, 60);
}

void save_slot() {
  for (byte i = 0; i < 4; i++) {
    slots[slot_next][i] = copied[i];
  }
  slot_next = (slot_next + 1) % 4;
  if (slot_used < 4) {
    slot_used++;
  }
  play(1047, 80);
}

void lamp_update(bool on) { // 20ms 마다 링 그리기
  if (millis() - last_frame < 20 || servo_busy()) {
    return;
  }
  last_frame = millis();

  if (mode == MODE_PALETTE && slot_used > 0 && millis() - last_slot >= 3000) { // 3초마다 다음 칸
    last_slot = millis();
    slot_show = (slot_show + 1) % slot_used;
    set_target(slots[slot_show]);
  }

  fade += ((on ? 1.0 : 0.0) - fade) * 0.05;
  float level = bright * fade * (overheat ? 0.5 : 1.0);
  if (mode == MODE_BREATH) { // 4초에 한 번 밝아졌다 어두워짐
    int p = (millis() / 8) % 500;
    int tri = p < 250 ? p : 500 - p;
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
}

// LED : 평소엔 채도만큼 밝게, 경보면 깜빡임
void led_update(bool on, bool alarm) {
  byte level = on ? led_level : 0;
  if (alarm) {
    level = ((millis() / 250) % 2) ? 255 : 0;
  }
  analogWrite(LED_PIN, 255 - level); // Active Low
}

// =============================================================
//  9. 온습도 : 과열, 온도 변화 알림                  (8차시)
// =============================================================
float temp_c = NAN, humi = NAN;
float start_temp = NAN; // 켠 뒤 처음 읽은 온도를 기준으로
bool recal_need = false;
unsigned long last_dht = 0;

void dht_update() {
  // 읽는 5ms 동안 인터럽트가 꺼진다 -> 서보 · 부저가 쉴 때, 5초에 한 번
  if (millis() - last_dht < 5000 || servo_busy() || sound_playing()) {
    return;
  }
  last_dht = millis();

  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    return;
  }
  temp_c = t;
  humi = h;
  if (isnan(start_temp)) {
    start_temp = t;
  }

  if (t > OVERHEAT_C && !overheat) {
    send_event(EVT_OVERHEAT);
  }
  overheat = t > OVERHEAT_C;

  // 조도센서는 온도에 따라 값이 변한다 -> 3℃ 넘게 바뀌면 다시 보정하라고 알린다
  if (!recal_need && fabs(t - start_temp) >= RECAL_DELTA_C) {
    recal_need = true;
    send_event(EVT_RECAL_NEED);
    play(330, 300);
  }
}

// =============================================================
//  10. 색 측정 · 보정                   (5차시 ADC + 7차시 NeoPixel)
// =============================================================
// 조도센서는 밝기만 안다 -> 링을 끔 / 빨강 / 초록 / 파랑 으로 바꿔 가며 잰다.
// 주변광을 빼고, 검정 = 0 ~ 흰색 = 1 로 맞춘 비율이 물건 색이다.
int read_cds() {
  long total = 0;
  for (int i = 0; i < 8; i++) {
    total += analogRead(CDS_PIN);
  }
  return total / 8;
}

void ring_fill(byte r, byte g, byte b, byte w) {
  for (int i = 0; i < RING_COUNT; i++) {
    ring.setPixelColor(i, ring.Color(r, g, b, w));
  }
  ring.show();
}

// 끔 -> R -> 끔 -> G -> 끔 -> B -> 끔.  각 색 값에서 앞뒤 "끔" 의 평균(주변광)을 뺀다
void measure(int out[3]) {
  while (servo_busy()) { // 서보가 자리를 잡고 신호를 끊을 때까지
    servo_rest();
  }

  int off[4];
  ring_fill(0, 0, 0, 0);
  delay(SETTLE_MS);
  off[0] = read_cds();

  for (byte c = 0; c < 3; c++) {
    ring_fill(c == 0 ? MEASURE_LEVEL : 0, c == 1 ? MEASURE_LEVEL : 0, c == 2 ? MEASURE_LEVEL : 0, 0);
    delay(SETTLE_MS);
    int lit = read_cds();

    ring_fill(0, 0, 0, 0);
    delay(SETTLE_MS);
    off[c + 1] = read_cds();

    out[c] = max(lit - (off[c] + off[c + 1]) / 2, 0);
  }
}

// 검정 = 0, 흰색 = 1 로 맞춘다
void normalize(const int raw[3], float n[3]) {
  for (byte c = 0; c < 3; c++) {
    int span = max(white_ref[c] - black_ref[c], 1);
    n[c] = constrain((float)(raw[c] - black_ref[c]) / span, 0.0, 1.0);
  }
}

// 비율 -> 무드등 색.  물체가 없으면 false.  hue 는 무채색이면 -1
bool to_color(const float n[3], byte rgbw[4], int &hue) {
  float mx = max(n[0], max(n[1], n[2]));
  float mn = min(n[0], min(n[1], n[2]));

  if (n[0] + n[1] + n[2] < EMPTY_TOTAL) {
    return false;
  }
  if ((mx - mn) / mx < GRAY_SAT) { // 무채색 -> 흰 조명
    rgbw[0] = rgbw[1] = rgbw[2] = 0;
    rgbw[3] = 255;
    hue = -1;
    return true;
  }

  float base = SAT_BOOST * mn;
  for (byte c = 0; c < 3; c++) {
    rgbw[c] = 255 * (n[c] - base) / (mx - base);
  }
  rgbw[3] = 0;

  float d = mx - mn, h; // 색상각 (부저 음 높이와 PC 표시용)
  if (mx == n[0]) {
    h = 60 * fmod((n[1] - n[2]) / d, 6);
  } else if (mx == n[1]) {
    h = 60 * ((n[2] - n[0]) / d + 2);
  } else {
    h = 60 * ((n[0] - n[1]) / d + 4);
  }
  hue = h < 0 ? h + 360 : h;
  return true;
}

// 재서 무드등을 그 색으로, PC 로 RESULT (물체가 없으면 ERROR 8)
void copy_color() {
  int raw[3];
  float n[3];
  byte rgbw[4];
  int hue;

  measure(raw);
  normalize(raw, n);
  if (!to_color(n, rgbw, hue)) {
    send_error(ERR_NO_OBJECT);
    play(220, 400);
    return;
  }

  byte d[RESULT_LEN];
  for (byte c = 0; c < 3; c++) {
    d[c * 2] = raw[c] >> 8;
    d[c * 2 + 1] = raw[c] & 0xFF;
    d[6 + c] = n[c] * 255;
  }
  unsigned int h = (hue < 0) ? 0xFFFF : hue;
  d[9] = h >> 8;
  d[10] = h & 0xFF;
  for (byte i = 0; i < 4; i++) {
    d[11 + i] = rgbw[i];
    copied[i] = rgbw[i];
  }
  send_packet(RSP_RESULT, d, RESULT_LEN);

  mode = MODE_COPY;
  set_target(copied);
  const unsigned int notes[] = {523, 587, 659, 698, 784, 880}; // 도 레 미 파 솔 라 : 빨강 -> 보라
  play(hue < 0 ? 1047 : notes[hue * 6 / 360], 150);
}

// ── 보정 : 잰 값을 PC 로 보내 "3. 보정 기준값" 에 옮겨 적는다 ──
byte cal_step = 0; // SW3 길게 : 0 이면 검정 차례, 1 이면 흰색 차례

void send_cal(byte kind, const int v[3]) { // kind : 0 검정, 1 흰색
  byte d[CAL_LEN] = {kind};
  for (byte c = 0; c < 3; c++) {
    d[1 + c * 2] = v[c] >> 8;
    d[2 + c * 2] = v[c] & 0xFF;
  }
  send_packet(RSP_CAL, d, CAL_LEN);
}

void cal_black() { // 원뿔 통을 씌우고 받침대를 비운 채로
  measure(black_ref);
  cal_new = true;
  cal_step = 1;
  send_cal(0, black_ref);
  send_event(EVT_CAL_BLACK);
  play(880, 100);
}

void cal_white() { // 받침대에 흰 종이를 올리고
  int w[3];
  measure(w);
  send_cal(1, w);
  cal_step = 0;

  for (byte c = 0; c < 3; c++) {
    if (w[c] - black_ref[c] < 20) { // 흰색과 검정이 거의 같다
      send_event(EVT_CAL_FAIL);
      play(220, 400);
      return;
    }
  }
  for (byte c = 0; c < 3; c++) {
    white_ref[c] = w[c];
  }
  cal_new = true;
  recal_need = false;
  send_event(EVT_CAL_OK);
  play(1047, 150);
}

// =============================================================
//  11. 단계 (평소 / 측정 준비) + 팔 (서보2)
// =============================================================
enum { STAGE_NORMAL, STAGE_READY };
byte stage = STAGE_NORMAL;

int arm_angle = ARM_HIGH;  // 지금 팔 각도
int arm_target = ARM_HIGH; // 손 따라가기 목표 (초음파가 정한다)
byte arm_fixed = 0;        // 0 = 손 따라가기, 그 밖 = PC 가 정한 각도
unsigned long last_arm = 0;

void prepare() {
  stage = STAGE_READY;
  cal_step = 0;
  servo_move(servo_cds, SERVO_CDS_PIN, CDS_DOWN); // 조도센서 내림
  send_event(EVT_READY);
  play(784, 120);
}

void finish() {
  stage = STAGE_NORMAL;
  servo_move(servo_cds, SERVO_CDS_PIN, CDS_UP); // 조도센서를 링 높이로
  send_event(EVT_NORMAL);
  play(523, 120);
}

void arm_update() { // 20ms 마다 2도씩 목표로 (갑자기 튀지 않게)
  if (millis() - last_arm < 20) {
    return;
  }
  last_arm = millis();

  int goal = arm_fixed ? arm_fixed : arm_target;
  if (stage == STAGE_READY) {
    goal = ARM_MEASURE;
  }
  if (arm_angle == goal) {
    return;
  }
  if (arm_angle < goal) {
    arm_angle = min(arm_angle + 2, goal);
  } else {
    arm_angle = max(arm_angle - 2, goal);
  }
  servo_move(servo_arm, SERVO_ARM_PIN, arm_angle);
}

// =============================================================
//  12. 초음파 : 사람 · 손 따라가기 · 안전 정지          (9차시)
// =============================================================
bool person = true; // 사람 있음 -> 무드등 켜짐
bool hand_stop = false;
int distance = 999; // 마지막 거리 (999 = 없음)
unsigned long last_sonar = 0, last_seen = 0, clear_since = 0;

int read_distance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // pulseInLong 은 micros() 로 재서 인터럽트가 끼어들어도 정확하다
  unsigned long t = pulseInLong(ECHO_PIN, HIGH, 150 * 58UL); // 150cm 까지
  return (t == 0) ? 999 : t / 58;
}

void sonar_update() {
  if (millis() - last_sonar < 100) { // 측정 간격 60ms 이상
    return;
  }
  last_sonar = millis();
  distance = read_distance();

  // 사람 : 30초 동안 1m 안에 아무도 없으면 꺼짐
  if (distance < PRESENCE_CM) {
    last_seen = millis();
  }
  bool was = person;
  person = millis() - last_seen < ABSENT_MS;
  if (person != was) {
    send_event(person ? EVT_PRESENT : EVT_ABSENT);
  }

  // 손 따라가기 : 가까우면 팔을 낮게, 멀면 높게
  if (distance >= FOLLOW_NEAR_CM && distance <= FOLLOW_FAR_CM) {
    arm_target = map(distance, FOLLOW_NEAR_CM, FOLLOW_FAR_CM, ARM_LOW, ARM_HIGH);
  }

  // 안전 정지 : 10cm 안이면 멈춤, 15cm 밖으로 1.5초 지나면 풀림
  if (distance < HAND_STOP_CM) {
    if (!hand_stop) {
      send_event(EVT_HAND_STOP);
      play(220, 200);
    }
    hand_stop = true;
    clear_since = 0;
  } else if (hand_stop && distance >= HAND_CLEAR_CM) {
    if (clear_since == 0) {
      clear_since = millis();
    } else if (millis() - clear_since >= 1500) {
      hand_stop = false;
      send_event(EVT_HAND_CLEAR);
    }
  }
}

// =============================================================
//  13. 진열대 : 릴레이 + TB6612                  (11 · 12차시)
// =============================================================
// 켤 때 : 릴레이 ON (모터 전원) -> 100ms 뒤 모터 출발
// 끌 때 : 모터 먼저 멈춤 -> 0.8초 뒤 (전류가 없을 때) 릴레이 OFF
//         전류가 흐를 때 접점을 끊으면 불꽃으로 접점이 상한다 (12차시)
enum { MOTOR_OFF, MOTOR_POWER, MOTOR_RUN, MOTOR_STOPPING };
byte motor_state = MOTOR_OFF;
unsigned long motor_since = 0;

bool relay_state = false;
unsigned long relay_changed = 0;

bool turn_on = true; // PC 가 끌 수 있다
byte turn_duty = 0;  // 0 = 가변저항, 90 ~ 255 = PC 가 정한 속도
byte duty_now = 0;

void relay_write(bool on) {
  relay_state = on;
  relay_changed = millis();
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

void motor_forward(byte duty) {
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(AIN1_PIN, HIGH);
  analogWrite(PWMA_PIN, duty);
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

// PC 가 정한 속도, 없으면 가변저항 (5% 미만은 끔, 그 위는 90 ~ 255)
byte want_duty() {
  if (!turn_on) {
    return 0;
  }
  if (turn_duty) {
    return turn_duty;
  }
  int adc = analogRead(POT_PIN);
  return (adc < 50) ? 0 : map(adc, 50, 1023, MIN_DUTY, 255);
}

// OFF -(돌릴 때)-> 릴레이 ON -> POWER -(100ms)-> RUN -(멈출 때)-> STOPPING -(0.8초)-> 릴레이 OFF -> OFF
void motor_update() {
  byte duty = want_duty();
  bool want = person && !hand_stop && stage == STAGE_NORMAL && duty > 0;
  unsigned long now = millis();

  if (motor_state == MOTOR_OFF) {
    if (want && now - relay_changed >= RELAY_HOLD_MS) {
      relay_write(true);
      motor_state = MOTOR_POWER;
      motor_since = now;
    }
  } else if (motor_state == MOTOR_POWER) {
    if (now - motor_since >= 100) { // 릴레이가 붙을 시간 (최대 10ms) + 여유
      motor_forward(duty);
      motor_state = MOTOR_RUN;
    }
  } else if (motor_state == MOTOR_RUN) {
    if (want) {
      analogWrite(PWMA_PIN, duty);
    } else {
      if (hand_stop) {
        motor_brake(); // 손 -> 빨리
      } else {
        motor_stop();
      }
      motor_state = MOTOR_STOPPING;
      motor_since = now;
    }
  } else { // MOTOR_STOPPING
    if (want) {
      motor_forward(duty);
      motor_state = MOTOR_RUN;
    } else if (now - motor_since >= 800 && now - relay_changed >= RELAY_HOLD_MS) {
      relay_write(false);
      motor_state = MOTOR_OFF;
    }
  }
  duty_now = (motor_state == MOTOR_RUN) ? duty : 0;
}

// =============================================================
//  14. UART 받기 + 명령 실행                          (5차시)
// =============================================================
// 1초마다 보내는 상태 (16바이트, docs/protocol.md 의 표)
void send_status() {
  byte d[STATUS_LEN];
  int t10 = isnan(temp_c) ? (int)0x8000 : (int)(temp_c * 10);
  unsigned int cm = (distance >= 999) ? 0xFFFF : distance;

  d[0] = t10 >> 8;
  d[1] = t10 & 0xFF;
  d[2] = isnan(humi) ? 255 : (byte)humi;
  d[3] = cm >> 8;
  d[4] = cm & 0xFF;
  d[5] = (person ? FLAG_PERSON : 0) | (hand_stop ? FLAG_HAND : 0) | (overheat ? FLAG_OVERHEAT : 0) |
         (cal_new ? FLAG_CAL_NEW : 0) | (relay_state ? FLAG_RELAY : 0) |
         (motor_state == MOTOR_RUN ? FLAG_MOTOR : 0) | (turn_on ? FLAG_TURN_EN : 0) |
         (recal_need ? FLAG_RECAL : 0);
  d[6] = mode;
  d[7] = duty_now;
  for (byte i = 0; i < 4; i++) {
    d[8 + i] = target[i];
  }
  d[12] = bright;
  d[13] = stage | (cal_step << 1);
  d[14] = arm_angle;
  d[15] = arm_fixed;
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
// LEN 이 맞는지, 준비 단계여야 하는 명령인지 먼저 본다
bool check(byte len, bool need_ready) {
  if (data_len != len) {
    send_error(ERR_DATA_LEN);
    return false;
  }
  if (need_ready && stage != STAGE_READY) {
    send_error(ERR_STAGE);
    return false;
  }
  return true;
}

// 값 하나가 범위 안인지 본다
bool in_range(byte v, byte lo, byte hi) {
  if (v < lo || v > hi) {
    send_error(ERR_VALUE);
    return false;
  }
  return true;
}

void run_command() {
  switch (command) {
  case CMD_PING:
    if (check(0, false)) {
      send_ack(command);
    }
    break;

  case CMD_GET_STATUS:
    if (check(0, false)) {
      send_status();
    }
    break;

  case CMD_PREPARE:
    if (check(0, false)) {
      send_ack(command);
      prepare();
    }
    break;

  case CMD_FINISH:
    if (check(0, false)) {
      send_ack(command);
      finish();
    }
    break;

  case CMD_MEASURE: // 응답을 먼저 보내고 측정 (약 7초)
    if (check(0, true)) {
      send_ack(command);
      copy_color();
    }
    break;

  case CMD_CAL_BLACK:
    if (check(0, true)) {
      send_ack(command);
      cal_black();
    }
    break;

  case CMD_CAL_WHITE:
    if (check(0, true)) {
      send_ack(command);
      cal_white();
    }
    break;

  case CMD_SAVE_SLOT:
    if (check(0, false)) {
      send_ack(command);
      save_slot();
    }
    break;

  case CMD_SET_MODE:
    if (check(1, false) && in_range(data[0], 0, MODE_COUNT - 1)) {
      send_ack(command);
      set_mode(data[0]);
    }
    break;

  case CMD_SET_COLOR:
    if (check(4, false)) {
      send_ack(command);
      for (byte i = 0; i < 4; i++) {
        copied[i] = data[i];
      }
      mode = MODE_COPY;
      set_target(copied);
    }
    break;

  case CMD_SET_BRIGHT:
    if (check(1, false) && in_range(data[0], 10, 255)) {
      send_ack(command);
      bright = data[0];
    }
    break;

  case CMD_SET_TURN: // 켜기 0/1, 속도 0 (가변저항) 또는 90 ~ 255
    if (check(2, false) && in_range(data[0], 0, 1) && (data[1] == 0 || in_range(data[1], MIN_DUTY, 255))) {
      send_ack(command);
      turn_on = data[0];
      turn_duty = data[1];
    }
    break;

  case CMD_SET_ARM: // 0 (손 따라가기) 또는 ARM_LOW ~ ARM_HIGH
    if (check(1, false) && (data[0] == 0 || in_range(data[0], ARM_LOW, ARM_HIGH))) {
      send_ack(command);
      arm_fixed = data[0];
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
  byte s, l;
  read_switches(s, l);

  if (s & 0x01) { // SW1 짧게 : 평소면 준비, 준비면 측정
    send_event(EVT_SW1);
    if (stage == STAGE_NORMAL) {
      prepare();
    } else {
      copy_color();
    }
  }
  if ((l & 0x01) && stage == STAGE_READY) { // SW1 길게 : 복귀
    send_event(EVT_SW1);
    finish();
  }
  if (s & 0x02) { // SW2 : 모드
    send_event(EVT_SW2);
    set_mode((mode + 1) % MODE_COUNT);
  }
  if (s & 0x04) { // SW3 짧게 : 색 저장
    send_event(EVT_SW3);
    save_slot();
  }
  if (l & 0x04) { // SW3 길게 : 보정 (검정 -> 흰색 차례로)
    if (stage != STAGE_READY) {
      send_error(ERR_STAGE);
      play(220, 200);
    } else if (cal_step == 0) {
      cal_black();
    } else {
      cal_white();
    }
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

  for (byte c = 0; c < 3; c++) { // 보정 기준값
    black_ref[c] = BLACK_REF[c];
    white_ref[c] = WHITE_REF[c];
  }

  ring.begin();
  dht.begin();
  servo_move(servo_cds, SERVO_CDS_PIN, CDS_UP);
  servo_move(servo_arm, SERVO_ARM_PIN, arm_angle);

  set_target(copied);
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
  dht_update();

  // 2. 출력
  motor_update();
  arm_update();
  servo_rest();
  lamp_update(person);
  led_update(person, overheat || hand_stop || recal_need);

  // 3. PC 로 상태 (1초마다)
  if (millis() - last_status >= 1000) {
    last_status = millis();
    send_status();
  }
}
