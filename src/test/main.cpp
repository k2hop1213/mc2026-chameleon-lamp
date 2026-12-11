/*
  기말 프로젝트 - 카멜레온 무드등  [0단계 : 색이 구분되는지 확인하는 테스트]

  NeoPixel 링 가운데 구멍에 조도센서를 넣고, 둘 다 아래(물체 쪽)를 보게 한다.
  조도센서는 검은 종이를 말아 감싸서 링 빛이 바로 들어가지 않게 한다.
  물체(색종이)는 링 아래 1 ~ 2cm. 종이컵 등으로 덮어 어둡게 한다.

  배선 (실습 배선 그대로)
    NeoPixel IN -> A4,  V+ -> 5V,  G -> GND
    조도센서    : 5V -> GL5528 -> A3 -> 10kΩ -> GND   (GL5528 만 점퍼선으로 늘려 링 가운데로)
    가변저항    -> A1    : SW3 누를 때 = 측정 밝기 (그 뒤로 고정)
                           검출 색이 켜진 뒤 = 그 색의 밝기
    SW1 (D10)   : 측정 -> 끝나면 검출한 색으로 링을 켠다
    SW2 (D11)   : 짧게 = 흰 종이 기준 저장,  1초 이상 길게 = 응답 속도 시험
    SW3 (D12)   : 빈 상태 저장 (물체를 치우고 누른다)

  색을 정하는 방법
    물체 몫 = 주변광 뺀 값 - 빈 상태(새는 빛)
    흰 기준이 있으면 각 색을 흰 종이 값으로 나눠 0 ~ 1 로 맞춘다
      (조도센서는 초록빛에 더 민감해서 그대로 쓰면 초록 쪽으로 치우친다)
    세 값이 거의 같으면 흰색 / 회색(W LED)
    아니면 색상 각도로 14가지 색 중 하나를 골라 진하게 켠다 (채도가 낮으면 W 를 섞어 "연한" 색)

  링 빛이 조도센서로 조금 새는 건 괜찮다. 센서 위치가 그대로면 새는 양이 매번 같으므로
  물체 없이 잰 값(빈 상태)을 빼면 물체가 돌려보낸 빛만 남는다.

  시리얼 9600 으로 결과를 표로 찍는다.  순서대로 해 본다.
    0. 물체를 치우고 SW3     -> 빈 상태 저장.  이때 R G B 가 1000 근처면 센서가 포화된 것
                              -> 가변저항으로 링 밝기를 낮춘다
    1. 흰 종이, 검은 종이   -> "물체 몫" 합계 차이가 커야 한다
    2. 빨강, 초록, 파랑, 노랑 -> "물체 몫" 비율이 색마다 확실히 달라야 한다
    3. 흰 종이를 놓고 SW2 짧게 -> 흰 기준 저장.  그 뒤로 SW1 결과 색이 정확해진다
    4. SW2 길게               -> 몇 ms 만에 값이 자리를 잡는지 보고 SETTLE_MS 를 정한다
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

const int NEO_PIN = A4;
const int CDS_PIN = A3;
const int POT_PIN = A1;
const int SW1_PIN = 10;
const int SW2_PIN = 11;
const int SW3_PIN = 12;

const int SETTLE_MS = 1000; // 색을 바꾼 뒤 읽기까지 기다리는 시간 (SW2 결과로 정한다)

Adafruit_NeoPixel ring(16, NEO_PIN, NEO_GRBW + NEO_KHZ800);

// ADC 를 8번 읽어 평균 (10차시 가변저항과 같은 방법)
int read_cds() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(CDS_PIN);
  }
  return sum / 8;
}

const int SHOW_LEVEL = 255;      // 검출한 색은 최대 255 로 계산하고, 실제 밝기는 가변저항으로 줄인다
const float GRAY_SAT = 0.15;     // 세 값 차이가 이보다 작으면 무채색
const long EMPTY_SUM = 20;       // 물체 몫 합계가 이보다 작으면 물체 없음 (흰 기준 없을 때)
const float EMPTY_TOTAL = 0.15;  // 0 ~ 1 로 맞춘 값 합계가 이보다 작으면 물체 없음 (흰 기준 있을 때)

void ring_fill(byte r, byte g, byte b, byte w = 0) {
  for (int i = 0; i < 16; i++) {
    ring.setPixelColor(i, ring.Color(r, g, b, w));
  }
  ring.show();
}

int base[3] = {0, 0, 0}; // 빈 상태에서 잰 R G B (주변광 뺀 값) = 새는 빛
bool has_base = false;
int lock_level = -1;     // SW3 때의 측정 밝기.  저장한 뒤로는 이 밝기로만 잰다 (새는 빛이 밝기에 따라 바뀌므로)

// 검출한 색 (최대 밝기 기준).  켜진 동안 가변저항이 실제 밝기를 정한다
byte shown[4] = {0, 0, 0, 0};
bool shown_on = false;
int last_pot = -100;

void show_with_pot() {
  int pot = analogRead(POT_PIN);
  last_pot = pot;
  int k = map(pot, 0, 1023, 0, 255);
  ring_fill(shown[0] * k / 255, shown[1] * k / 255, shown[2] * k / 255, shown[3] * k / 255);
}

void show_color(byte r, byte g, byte b, byte w) {
  shown[0] = r;
  shown[1] = g;
  shown[2] = b;
  shown[3] = w;
  shown_on = true;
  show_with_pot();
}
long white[3] = {0, 0, 0}; // 흰 종이의 물체 몫
bool has_white = false;

// 색상 각도 -> 색 이름과 링에 켤 색.  반사광 비율을 그대로 켜면 색이 연하고 서로 비슷해 보이므로
// 각도 구간마다 LED 에서 잘 구분되는 진한 색을 하나씩 정해 둔다.
// 구간 경계는 시리얼에 찍히는 "색상 ○도" 를 보고 실제 색종이에 맞게 고친다.
struct HueColor {
  int upto;         // 색상 각도가 이 값보다 작으면 이 색
  const char *name;
  byte r, g, b;
};

const HueColor HUES[] = {
  { 10, "빨강", 255,   0,   0},
  { 25, "다홍", 255,  25,   0},
  { 40, "주황", 255,  60,   0},
  { 55, "귤색", 255, 110,   0},
  { 70, "노랑", 255, 190,   0},
  { 95, "연두", 140, 255,   0},
  {150, "초록",   0, 255,   0},
  {175, "청록",   0, 255, 110},
  {200, "하늘",   0, 180, 255},
  {230, "파랑",   0,  50, 255},
  {255, "남색",  30,   0, 255},
  {280, "보라", 110,   0, 255},
  {310, "자주", 200,   0, 180},
  {340, "분홍", 255,   0,  90},
  {361, "빨강", 255,   0,   0},
};

const HueColor &hue_color(int hue) {
  for (byte i = 0; i < sizeof(HUES) / sizeof(HUES[0]) - 1; i++) {
    if (hue < HUES[i].upto) return HUES[i];
  }
  return HUES[sizeof(HUES) / sizeof(HUES[0]) - 1];
}

const float PASTEL_SAT = 0.35;  // 채도가 이보다 낮으면 "연한" 색 (W 를 섞는다)
const byte PASTEL_W = 110;      // 연한 색에 섞는 W 양
const float GRAY_LIGHT = 0.6;   // 무채색일 때 흰 기준 대비 밝기가 이보다 낮으면 회색

// 물체 몫 3개로 색을 정하고 링을 그 색으로 켠다
void show_detected(const long obj[3]) {
  float n[3];
  if (has_white) { // 흰 종이 = 1 로 맞춘다
    for (byte c = 0; c < 3; c++) {
      n[c] = white[c] > 0 ? constrain((float)obj[c] / white[c], 0.0, 1.5) : 0;
    }
    if (n[0] + n[1] + n[2] < EMPTY_TOTAL) {
      Serial.println(F("  -> 물체 없음 / 너무 어두움"));
      return;
    }
  } else {
    if (obj[0] + obj[1] + obj[2] < EMPTY_SUM) {
      Serial.println(F("  -> 물체 없음 / 너무 어두움"));
      return;
    }
    for (byte c = 0; c < 3; c++) {
      n[c] = obj[c];
    }
  }

  float mx = max(n[0], max(n[1], n[2]));
  float mn = min(n[0], min(n[1], n[2]));
  float sat = (mx - mn) / mx;
  if (sat < GRAY_SAT) { // 셋이 비슷 -> 무채색
    float light = (n[0] + n[1] + n[2]) / 3; // 흰 기준이 있을 때만 의미 있다 (흰 종이 = 1)
    if (has_white && light < GRAY_LIGHT) {
      show_color(0, 0, 0, 60);
      Serial.println(F("  -> 검출 : 회색  (링 W 약하게)"));
    } else {
      show_color(0, 0, 0, SHOW_LEVEL);
      Serial.println(F("  -> 검출 : 흰색  (링 W)"));
    }
    return;
  }

  // 색상 각도 (0 빨강, 120 초록, 240 파랑)
  float d = mx - mn, h;
  if (mx == n[0]) {
    h = 60 * fmod((n[1] - n[2]) / d, 6);
  } else if (mx == n[1]) {
    h = 60 * ((n[2] - n[0]) / d + 2);
  } else {
    h = 60 * ((n[0] - n[1]) / d + 4);
  }
  if (h < 0) {
    h += 360;
  }

  const HueColor &hc = hue_color((int)h);
  bool pastel = sat < PASTEL_SAT;
  show_color(hc.r, hc.g, hc.b, pastel ? PASTEL_W : 0);

  Serial.print(F("  -> 검출 : "));
  if (pastel) {
    Serial.print(F("연한 "));
  }
  Serial.print(hc.name);
  Serial.print(F("  (색상 "));
  Serial.print((int)h);
  Serial.print(F("도, 채도 "));
  Serial.print((int)(sat * 100));
  Serial.println(F("%)"));
  if (!has_white) {
    Serial.println(F("     (흰 종이로 SW2 짧게 -> 흰 기준을 저장하면 더 정확하다)"));
  }
}

void print_ratio(const char* title, long r, long g, long b) {
  long total = r + g + b;
  Serial.print(title);
  Serial.print(r);
  Serial.print(' ');
  Serial.print(g);
  Serial.print(' ');
  Serial.print(b);
  Serial.print(F("  합계 "));
  Serial.print(total);
  if (total > 0) {
    Serial.print(F("  비율 R "));
    Serial.print(r * 100 / total);
    Serial.print(F("% G "));
    Serial.print(g * 100 / total);
    Serial.print(F("% B "));
    Serial.print(b * 100 / total);
    Serial.print(F("%"));
  }
}

// 끔 -> 빨강 -> 초록 -> 파랑 순서로 재서 표 한 줄을 찍는다.
// what : 0 = 측정 후 검출한 색으로 켜기,  1 = 빈 상태 저장,  2 = 흰 기준 저장
const unsigned long START_DELAY_MS = 1500; // 버튼 누른 뒤 손을 치울 시간 (센서를 손으로 들고 있으면 0)

void measure_once(byte what = 0) {
  // 측정 밝기 : SW3 을 누를 때는 가변저항 값으로 정해서 고정하고, 그 뒤로는 고정한 값으로만 잰다
  int level = map(analogRead(POT_PIN), 0, 1023, 20, 255);
  if (what == 1) {
    lock_level = level;
  } else if (lock_level >= 0) {
    level = lock_level;
  }
  shown_on = false; // 측정하는 동안은 검출 색 표시를 멈춘다
  int v[4];
  int off[4]; // 색마다 앞뒤로 잰 "끔" 값 (주변광)

  // 손 그림자가 측정에 섞이지 않게 잠깐 기다린다 (링이 흐리게 깜빡이는 동안 손을 치운다)
  if (START_DELAY_MS > 0) {
    Serial.println(F("측정 준비 : 손을 치우세요"));
  }
  for (int i = 0; i < 3 && START_DELAY_MS > 0; i++) {
    ring_fill(0, 0, 0, 20);
    delay(START_DELAY_MS / 6);
    ring_fill(0, 0, 0);
    delay(START_DELAY_MS / 6);
  }

  // 끔 -> R -> 끔 -> G -> 끔 -> B -> 끔
  // 각 색에서 바로 앞뒤 "끔" 의 평균을 뺀다 -> 측정 중에 주변 밝기가 조금 변해도 따라간다
  delay(SETTLE_MS);
  off[0] = read_cds();
  for (byte c = 0; c < 3; c++) {
    ring_fill(c == 0 ? level : 0, c == 1 ? level : 0, c == 2 ? level : 0);
    delay(SETTLE_MS);
    v[c + 1] = read_cds();
    ring_fill(0, 0, 0);
    delay(SETTLE_MS);
    off[c + 1] = read_cds();
  }
  v[0] = off[0]; // 표에 찍을 "끔" 값

  int r = max(v[1] - (off[0] + off[1]) / 2, 0);
  int g = max(v[2] - (off[1] + off[2]) / 2, 0);
  int b = max(v[3] - (off[2] + off[3]) / 2, 0);
  if (abs(off[3] - off[0]) > 30) {
    Serial.println(F("  [주의] 측정하는 동안 주변 밝기가 많이 변했다 (손이 움직였나?)  측정 끝날 때까지 가만히"));
  }

  Serial.print(F("밝기 "));
  Serial.print(level);
  Serial.print(F(" | 끔 "));
  Serial.print(v[0]);
  Serial.print(F("  R "));
  Serial.print(v[1]);
  Serial.print(F("  G "));
  Serial.print(v[2]);
  Serial.print(F("  B "));
  Serial.print(v[3]);
  if (v[1] > 1000 || v[2] > 1000 || v[3] > 1000) {
    Serial.print(F("  [포화! 밝기를 낮춘다]"));
  }
  Serial.println();

  if (what == 1) {
    base[0] = r;
    base[1] = g;
    base[2] = b;
    has_base = true;
    print_ratio("  [빈 상태 저장] 새는 빛 ", r, g, b);
    Serial.println();
    Serial.print(F("  측정 밝기 고정 : "));
    Serial.print(lock_level);
    Serial.println(F("  (바꾸려면 가변저항을 맞추고 SW3 부터 다시.  이제 가변저항은 검출 색 밝기)"));
    return;
  }

  print_ratio("  주변광 뺀 값 ", r, g, b);
  Serial.println();

  // 새는 빛까지 빼면 물체가 돌려보낸 빛만 남는다
  long obj[3] = {r, g, b};
  if (has_base) {
    for (byte c = 0; c < 3; c++) {
      obj[c] = max((long)obj[c] - base[c], 0L);
    }
    print_ratio("  물체 몫      ", obj[0], obj[1], obj[2]);
    Serial.println();
  } else {
    Serial.println(F("  (물체를 치우고 SW3 을 누르면 새는 빛을 빼서 보여 준다)"));
  }

  if (what == 2) {
    const char *names[] = {"R", "G", "B"};
    bool saturated = v[1] > 1000 || v[2] > 1000 || v[3] > 1000;
    has_white = true;
    for (byte c = 0; c < 3; c++) {
      white[c] = obj[c];
      if (obj[c] < 10) { // 흰 종이가 검은 종이보다 10 도 안 밝다
        has_white = false;
      }
    }
    if (has_white) {
      Serial.println(F("  [흰 기준 저장]"));
      show_color(0, 0, 0, SHOW_LEVEL);
      return;
    }

    Serial.print(F("  [흰 기준 실패] 흰 종이 - 검은 종이 :"));
    for (byte c = 0; c < 3; c++) {
      Serial.print(' ');
      Serial.print(names[c]);
      Serial.print(' ');
      Serial.print(obj[c]);
    }
    Serial.println(F("  (각각 10 이상이어야 한다)"));
    if (!has_base) {
      Serial.println(F("     원인 : 검은 종이 기준(SW3)이 없다 -> 검은 종이로 SW3 부터"));
    } else if (saturated) {
      Serial.println(F("     원인 : 센서 포화 (값 1000 넘음) -> 가변저항으로 밝기를 낮추고 SW3 부터 다시"));
    } else {
      Serial.println(F("     원인 : 흰 종이와 검은 종이 차이가 작다 (새는 빛이 대부분)"));
      Serial.println(F("            -> 종이를 통 끝에 더 가깝게, 같은 자리에 놓았는지 확인"));
      Serial.println(F("            -> B 만 작으면 : 조도센서는 파란빛에 둔하다. 밝기를 올리고 SW3 부터 다시"));
    }
    ring_fill(0, 0, 0);
    return;
  }

  show_detected(obj); // 마지막에 검출한 색으로 링을 켠다
}

// 빨강을 켠 순간과 끈 순간부터 5ms 마다 값을 찍는다 -> 조도센서 반응 시간
void response_test() {
  int level = map(analogRead(POT_PIN), 0, 1023, 20, 255);
  Serial.println(F("응답 시험 : 시간(ms), 값   [켤 때]"));
  ring_fill(0, 0, 0);
  delay(500);

  unsigned long t0 = millis();
  ring_fill(level, 0, 0);
  for (int i = 0; i <= 60; i++) { // 300ms
    Serial.print(millis() - t0);
    Serial.print(F(", "));
    Serial.println(analogRead(CDS_PIN));
    delay(5);
  }

  Serial.println(F("[끌 때]"));
  t0 = millis();
  ring_fill(0, 0, 0);
  for (int i = 0; i <= 60; i++) {
    Serial.print(millis() - t0);
    Serial.print(F(", "));
    Serial.println(analogRead(CDS_PIN));
    delay(5);
  }
  Serial.println(F("끝"));
}

// 스위치는 간단히 폴링 (테스트용).  누르는 순간만 잡는다
bool pressed(int pin, bool& prev) {
  bool now = digitalRead(pin) == LOW;
  bool fell = now && !prev;
  prev = now;
  if (fell) {
    delay(30); // 채터링
  }
  return fell;
}

bool p1 = false, p2 = false, p3 = false;

void setup() {
  Serial.begin(9600);
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(SW3_PIN, INPUT_PULLUP);
  ring.begin();
  ring_fill(0, 0, 0);
  Serial.println(F("카멜레온 테스트 : SW1 측정 + 검출 색 켜기, SW2 흰 기준 (길게 : 응답 시험), SW3 빈 상태 저장"));
}

void loop() {
  if (pressed(SW1_PIN, p1)) {
    measure_once(0);
  }
  if (pressed(SW2_PIN, p2)) {
    unsigned long t0 = millis(); // 뗄 때까지 기다려 누른 시간을 잰다
    while (digitalRead(SW2_PIN) == LOW) {
    }
    p2 = false;
    if (millis() - t0 >= 1000) {
      response_test();
    } else {
      measure_once(2); // 흰 종이 기준
    }
  }
  if (pressed(SW3_PIN, p3)) {
    measure_once(1); // 빈 상태 = 새는 빛
  }

  // 검출 색이 켜져 있으면 가변저항으로 밝기 조절 (값이 조금 이상 바뀔 때만 다시 보낸다)
  if (shown_on && abs(analogRead(POT_PIN) - last_pot) > 8) {
    show_with_pot();
  }
}
