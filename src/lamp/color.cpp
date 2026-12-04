/*
  색 측정 · 보정 · 색 복사                 (5차시 ADC + 7차시 NeoPixel)

  조도센서는 밝기만 안다 -> 링을 끔 / 빨강 / 초록 / 파랑 으로 바꿔 가며 잰다.
  주변광을 빼고, 검정(빈 받침대) = 0 ~ 흰색(흰 종이) = 1 로 맞춘 비율이 물건 색이다.
*/

#include "lamp.h"

int black_ref[3], white_ref[3]; // 실제로 쓰는 보정 값 (처음엔 lamp.h 의 BLACK_REF, WHITE_REF)
bool cal_new = false;           // 다시 쟀다 -> lamp.h 에 옮겨 적어야 한다
byte cal_step = 0;              // SW3 길게 : 0 이면 검정 차례, 1 이면 흰색 차례

void color_init() {
  for (byte c = 0; c < 3; c++) {
    black_ref[c] = BLACK_REF[c];
    white_ref[c] = WHITE_REF[c];
  }
}

// =============================================================
//  1. 재기
// =============================================================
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
  unsigned long t = millis();
  while (!quiet_time() && millis() - t < 25) { // 서보 펄스가 끝날 때까지
  }
  ring.show();
  quiet_used();
}

// 끔 -> R -> 끔 -> G -> 끔 -> B -> 끔.  각 색 값에서 앞뒤 "끔" 의 평균(주변광)을 뺀다
void measure(int out[3]) {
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

// =============================================================
//  2. 값 -> 색
// =============================================================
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

// =============================================================
//  3. 색 복사 : 재서 무드등을 그 색으로, PC 로 RESULT
// =============================================================
void copy_color() {
  int raw[3];
  float n[3];
  byte rgbw[4];
  int hue;

  measure(raw);
  normalize(raw, n);
  if (!to_color(n, rgbw, hue)) {
    send_error(ERR_NO_OBJECT);
    play(16, 400);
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
  const byte notes[] = {8, 7, 6, 5, 4, 3}; // 빨강 -> 보라 로 갈수록 높은 음
  play(hue < 0 ? 3 : notes[hue * 6 / 360], 150);
}

// =============================================================
//  4. 보정 : 잰 값을 PC 로 보내 lamp.h 에 옮겨 적는다
// =============================================================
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
  play(4, 100);
}

void cal_white() { // 받침대에 흰 종이를 올리고
  int w[3];
  measure(w);
  send_cal(1, w);
  cal_step = 0;

  for (byte c = 0; c < 3; c++) {
    if (w[c] - black_ref[c] < 20) { // 흰색과 검정이 거의 같다
      send_event(EVT_CAL_FAIL);
      play(16, 400);
      return;
    }
  }
  for (byte c = 0; c < 3; c++) {
    white_ref[c] = w[c];
  }
  cal_new = true;
  recal_need = false;
  send_event(EVT_CAL_OK);
  play(3, 150);
}
