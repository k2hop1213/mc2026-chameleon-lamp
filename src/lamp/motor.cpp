/*
  회전 진열대 : 릴레이 + TB6612FNG + DC 모터          (11 · 12차시)

  켤 때 : 릴레이 ON (모터 전원) -> 100ms 뒤 모터 출발
  끌 때 : 모터 먼저 멈춤 -> 0.8초 뒤 (전류가 없을 때) 릴레이 OFF
          전류가 흐를 때 접점을 끊으면 불꽃으로 접점이 상한다 (12차시)
*/

#include "lamp.h"

const int RELAY_ON = HIGH; // 점퍼 H
const int RELAY_OFF = LOW;

byte motor_state = MOTOR_OFF;
unsigned long motor_since = 0;

bool relay_state = false;
unsigned long relay_changed = 0;

bool turn_on = true; // PC 가 끌 수 있다
byte turn_duty = 0;  // 0 = 가변저항, 90 ~ 255 = PC 가 정한 속도
byte duty_now = 0;

// =============================================================
//  1. 릴레이 · 모터 동작
// =============================================================
void relay_write(bool on) {
  relay_state = on;
  relay_changed = millis();
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

void motor_forward(byte duty) {
  digitalWrite(AIN2_PIN, LOW);
  digitalWrite(AIN1_PIN, HIGH);
  set_duty(duty);
}

void motor_stop() { // AIN1 L, AIN2 L : 관성으로 멈춤
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  set_duty(255);
}

void motor_brake() { // AIN1 H, AIN2 H : 빨리 멈춤
  digitalWrite(AIN1_PIN, HIGH);
  digitalWrite(AIN2_PIN, HIGH);
  set_duty(255);
}

void motor_init() {
  digitalWrite(RELAY_PIN, RELAY_OFF); // 출력으로 바꾸기 전에 꺼진 값부터 (12차시)
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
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

// =============================================================
//  2. 상태 기계
// =============================================================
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
      set_duty(duty);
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
