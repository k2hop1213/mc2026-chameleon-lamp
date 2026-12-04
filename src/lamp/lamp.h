/*
  카멜레온 무드등 - 공통 설정

  파일 나눔
    main.cpp     setup / loop, 스위치 처리, 단계 (평소 / 측정 준비), 팔
    timers.cpp   인터럽트 : 스위치 PCINT, Timer1 서보 2개, Timer2 모터 PWM + 부저
    color.cpp    색 측정, 보정, 색 복사
    light.cpp    무드등 (NeoPixel), 모드, 저장한 색, LED
    sensors.cpp  초음파 (사람 · 손), DHT22 (온도)
    motor.cpp    진열대 : 릴레이 + TB6612
    uart.cpp     PC 와 패킷 주고받기, 명령 실행, 상태 보내기

  extern : "이 변수는 다른 .cpp 파일에 만들어 두었다" 는 뜻.  여러 파일이 같은 변수를 같이 쓴다.
*/

#pragma once

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

#include "protocol.h"

// =============================================================
//  1. 핀
// =============================================================
const int NEO_PIN = A4;  // NeoPixel 링
const int CDS_PIN = A3;  // 조도센서
const int POT_PIN = A1;  // 가변저항
const int TRIG_PIN = A5; // 초음파
const int ECHO_PIN = 13;
const int DHT_PIN = 6;
const int AIN1_PIN = 7;  // TB6612
const int AIN2_PIN = 8;
const int RELAY_PIN = 9;
const int LED_PIN = 5;   // Active Low
// 서보1 A0 (PC0), 서보2 D4 (PD4), 부저 A2 (PC2), PWMA D3 (PD3) 는 레지스터로 다룬다
// SW1 ~ SW3 D10 ~ D12 (PB2 ~ PB4)

const int RING_COUNT = 16;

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
//  3. 보정 기준값  (PC 의 CAL 기록을 보고 옮겨 적는다)
// =============================================================
// 검정 = 원뿔 통을 씌운 빈 받침대, 흰색 = 흰 종이.  R, G, B 순서
const int BLACK_REF[3] = {30, 30, 30};
const int WHITE_REF[3] = {300, 300, 300};

// =============================================================
//  4. 상태 번호
// =============================================================
enum { STAGE_NORMAL, STAGE_READY };                              // 단계
enum { MODE_COPY, MODE_PALETTE, MODE_BREATH, MODE_COUNT };       // 무드등 모드
enum { MOTOR_OFF, MOTOR_POWER, MOTOR_RUN, MOTOR_STOPPING };      // 진열대

// =============================================================
//  5. 여러 파일이 같이 쓰는 것
// =============================================================
extern Adafruit_NeoPixel ring;
extern DHT dht;

// main.cpp
extern byte stage;
extern int arm_angle, arm_target;
extern byte arm_fixed;
void prepare();
void finish();

// timers.cpp
extern volatile byte sw_event, sw_long;
extern volatile byte note_half;
void servo_begin();
void servo_write(byte n, int angle);
bool quiet_time();
void quiet_used();
void timer2_init();
void set_duty(byte duty);
void play(byte half, unsigned int ms);

// color.cpp
extern int black_ref[3], white_ref[3];
extern bool cal_new;
extern byte cal_step;
void color_init();
void cal_black();
void cal_white();
void copy_color();

// light.cpp
extern byte mode, bright;
extern byte target[4], copied[4];
extern bool overheat;
void set_target(const byte c[4]);
void set_mode(byte m);
void save_slot();
void lamp_update(bool on);
void led_update(bool alarm);

// sensors.cpp
extern bool person, hand_stop, recal_need;
extern int distance;
extern float temp_c, humi;
void sonar_init();
void sonar_update();
void dht_update();

// motor.cpp
extern byte motor_state, duty_now, turn_duty;
extern bool relay_state, turn_on;
void motor_init();
void motor_update();

// uart.cpp
void send_packet(byte cmd, const byte *payload, byte len);
void send_error(byte code);
void send_event(byte code);
void uart_update();
void send_status();
