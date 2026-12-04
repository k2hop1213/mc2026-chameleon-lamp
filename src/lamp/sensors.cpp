/*
  센서 : 초음파 HC-SR04 (9차시), 온습도 DHT22 (8차시)
*/

#include "lamp.h"

// =============================================================
//  1. 초음파 : 사람 · 손 따라가기 · 안전 정지          (9차시)
// =============================================================
bool person = true; // 사람 있음 -> 무드등 켜짐
bool hand_stop = false;
int distance = 999; // 마지막 거리 (999 = 없음)
unsigned long last_sonar = 0, last_seen = 0, clear_since = 0;

void sonar_init() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
}

int read_distance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // pulseInLong 은 micros() 로 재서 인터럽트가 많아도 정확하다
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
      play(16, 200);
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
//  2. 온습도 : 과열, 온도 변화 알림                  (8차시)
// =============================================================
float temp_c = NAN, humi = NAN;
float start_temp = NAN; // 켠 뒤 처음 읽은 온도를 기준으로
bool recal_need = false;
unsigned long last_dht = 0;

void dht_update() {
  // 읽는 5ms 동안 인터럽트가 꺼진다 -> 서보 펄스 직후, 부저가 쉴 때, 5초에 한 번
  if (millis() - last_dht < 5000 || note_half != 0 || !quiet_time()) {
    return;
  }
  last_dht = millis();
  dht.read(true);
  quiet_used();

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
    play(6, 300);
  }
}
