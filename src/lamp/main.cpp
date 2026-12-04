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

  핀 · 설정값 · 파일 나눔은 lamp.h
*/

#include "lamp.h"

Adafruit_NeoPixel ring(RING_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);

// =============================================================
//  1. 단계 (평소 / 측정 준비)
// =============================================================
byte stage = STAGE_NORMAL;

void prepare() {
  stage = STAGE_READY;
  cal_step = 0;
  servo_write(0, CDS_DOWN); // 조도센서 내림
  send_event(EVT_READY);
  play(5, 120);
}

void finish() {
  stage = STAGE_NORMAL;
  servo_write(0, CDS_UP); // 조도센서를 링 높이로
  send_event(EVT_NORMAL);
  play(7, 120);
}

// =============================================================
//  2. 팔 (서보2)
// =============================================================
int arm_angle = ARM_HIGH;  // 지금 각도
int arm_target = ARM_HIGH; // 손 따라가기 목표 (sensors.cpp 가 정한다)
byte arm_fixed = 0;        // 0 = 손 따라가기, 그 밖 = PC 가 정한 각도
unsigned long last_arm = 0;

void arm_update() { // 20ms 마다 2도씩 목표로 (갑자기 튀지 않게)
  if (millis() - last_arm < 20) {
    return;
  }
  last_arm = millis();

  int goal = arm_fixed ? arm_fixed : arm_target;
  if (stage == STAGE_READY) {
    goal = ARM_MEASURE;
  }
  if (arm_angle < goal) {
    arm_angle = min(arm_angle + 2, goal);
  } else if (arm_angle > goal) {
    arm_angle = max(arm_angle - 2, goal);
  }
  servo_write(1, arm_angle);
}

// =============================================================
//  3. 스위치 (ISR 이 세운 깃발을 처리)
// =============================================================
void handle_switches() {
  noInterrupts(); // 깃발을 읽고 지우는 사이에 ISR 이 끼어들지 않게
  byte s = sw_event, l = sw_long;
  sw_event = 0;
  sw_long = 0;
  interrupts();

  if (s & 0x01) { // SW1 짧게
    send_event(EVT_SW1);
    if (stage == STAGE_NORMAL) {
      prepare();
    } else {
      copy_color();
    }
  }
  if ((l & 0x01) && stage == STAGE_READY) { // SW1 길게
    send_event(EVT_SW1);
    finish();
  }
  if (s & 0x02) { // SW2
    send_event(EVT_SW2);
    set_mode((mode + 1) % MODE_COUNT);
  }
  if (s & 0x04) { // SW3 짧게
    send_event(EVT_SW3);
    save_slot();
  }
  if (l & 0x04) { // SW3 길게 : 검정 -> 흰색 차례로
    if (stage != STAGE_READY) {
      send_error(ERR_STAGE);
      play(16, 200);
    } else if (cal_step == 0) {
      cal_black();
    } else {
      cal_white();
    }
  }
}

// =============================================================
//  4. setup / loop
// =============================================================
void setup() {
  Serial.begin(9600); // 8N1

  motor_init(); // 릴레이는 꺼진 값부터
  sonar_init();
  color_init();

  digitalWrite(LED_PIN, HIGH); // Active Low : 꺼짐
  pinMode(LED_PIN, OUTPUT);

  pinMode(10, INPUT_PULLUP); // SW1 ~ SW3 : 핀 변화 인터럽트 (2차시)
  pinMode(11, INPUT_PULLUP);
  pinMode(12, INPUT_PULLUP);
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT2) | (1 << PCINT3) | (1 << PCINT4);

  ring.begin();
  dht.begin();
  timer2_init();
  servo_write(0, CDS_UP); // 각도를 먼저 정하고 펄스 시작 (10차시)
  servo_write(1, arm_angle);
  servo_begin();

  set_target(copied);
}

unsigned long last_status = 0;

void loop() {
  // 1. 입력
  uart_update(); // PC 명령
  handle_switches();
  sonar_update();
  dht_update();

  // 2. 출력
  motor_update();
  arm_update();
  lamp_update(person);
  led_update(overheat || hand_stop || recal_need);

  // 3. PC 로 상태 (1초마다)
  if (millis() - last_status >= 1000) {
    last_status = millis();
    send_status();
  }
}
