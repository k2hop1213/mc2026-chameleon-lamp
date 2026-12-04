/*
  무드등 (NeoPixel 링) 과 LED                         (7차시)
*/

#include "lamp.h"

byte mode = MODE_COPY;
byte target[4] = {0, 0, 0, 120}; // 바뀌어 갈 색 R G B W
byte copied[4] = {0, 0, 0, 120}; // 마지막으로 복사한 색
float shown[4] = {0, 0, 0, 0};   // 지금 보이는 색 (조금씩 target 으로)

byte slots[4][4]; // 저장한 색 4칸
byte slot_used = 0, slot_next = 0, slot_show = 0;

byte bright = 200;    // 무드등 밝기 (PC 가 바꾼다)
byte led_level = 0;   // LED 밝기 = 원색에 가까운 정도
float fade = 0;       // 0 꺼짐 ~ 1 켜짐 (사람이 오가면 천천히)
bool overheat = false;
unsigned long last_frame = 0, last_slot = 0;

// =============================================================
//  1. 색 정하기
// =============================================================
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
  play(4, 60);
}

void save_slot() {
  for (byte i = 0; i < 4; i++) {
    slots[slot_next][i] = copied[i];
  }
  slot_next = (slot_next + 1) % 4;
  if (slot_used < 4) {
    slot_used++;
  }
  play(3, 80);
}

// =============================================================
//  2. 링 그리기 (20ms 마다)
// =============================================================
void lamp_update(bool on) {
  if (millis() - last_frame < 20 || !quiet_time()) {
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
  quiet_used();
}

// =============================================================
//  3. LED : 평소엔 채도만큼 밝게, 경보면 깜빡임
// =============================================================
void led_update(bool alarm) {
  byte level = person ? led_level : 0;
  if (alarm) {
    level = ((millis() / 250) % 2) ? 255 : 0;
  }
  analogWrite(LED_PIN, 255 - level); // Active Low, Timer0 PWM (D5 = OC0B)
}
