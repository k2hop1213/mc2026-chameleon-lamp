/*
  기말 프로젝트 - 카멜레온 무드등  [0단계 : 색이 구분되는지 확인하는 테스트]

  NeoPixel 링 가운데 구멍에 조도센서를 넣고, 둘 다 아래(물체 쪽)를 보게 한다.
  조도센서는 검은 종이를 말아 감싸서 링 빛이 바로 들어가지 않게 한다.
  물체(색종이)는 링 아래 1 ~ 2cm. 종이컵 등으로 덮어 어둡게 한다.

  배선 (실습 배선 그대로)
    NeoPixel IN -> A4,  V+ -> 5V,  G -> GND
    조도센서    : 5V -> GL5528 -> A3 -> 10kΩ -> GND   (GL5528 만 점퍼선으로 늘려 링 가운데로)
    가변저항    -> A1    : 측정할 때 링 밝기 (빛이 모자라거나 넘칠 때 조절)
    SW1 (D10)   : 한 번 측정
    SW2 (D11)   : 응답 속도 시험 (조도센서가 빛 변화를 따라가는 시간)
    SW3 (D12)   : 자동 측정 켜기 / 끄기 (1.5초마다)

  시리얼 9600 으로 결과를 표로 찍는다.  순서대로 해 본다.
    1. 흰 종이, 검은 종이   -> "합계" 차이가 커야 한다 (작으면 빛이 새는 것)
    2. 빨강, 초록, 파랑, 노랑 -> "비율" 이 색마다 확실히 달라야 한다
    3. SW2                  -> 몇 ms 만에 값이 자리를 잡는지 보고 SETTLE_MS 를 정한다
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

const int NEO_PIN = A4;
const int CDS_PIN = A3;
const int POT_PIN = A1;
const int SW1_PIN = 10;
const int SW2_PIN = 11;
const int SW3_PIN = 12;

const int SETTLE_MS = 80; // 색을 바꾼 뒤 읽기까지 기다리는 시간 (SW2 결과로 정한다)

Adafruit_NeoPixel ring(16, NEO_PIN, NEO_GRBW + NEO_KHZ800);

// ADC 를 8번 읽어 평균 (10차시 가변저항과 같은 방법)
int read_cds() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(CDS_PIN);
  }
  return sum / 8;
}

void ring_fill(byte r, byte g, byte b) {
  for (int i = 0; i < 16; i++) {
    ring.setPixelColor(i, ring.Color(r, g, b, 0));
  }
  ring.show();
}

// 끔 -> 빨강 -> 초록 -> 파랑 순서로 재서 표 한 줄을 찍는다
void measure_once() {
  int level = map(analogRead(POT_PIN), 0, 1023, 20, 255);
  int v[4];

  ring_fill(0, 0, 0);
  delay(SETTLE_MS);
  v[0] = read_cds(); // 주변광

  ring_fill(level, 0, 0);
  delay(SETTLE_MS);
  v[1] = read_cds();

  ring_fill(0, level, 0);
  delay(SETTLE_MS);
  v[2] = read_cds();

  ring_fill(0, 0, level);
  delay(SETTLE_MS);
  v[3] = read_cds();

  ring_fill(0, 0, 0);

  int r = max(v[1] - v[0], 0);
  int g = max(v[2] - v[0], 0);
  int b = max(v[3] - v[0], 0);
  long total = (long)r + g + b;

  Serial.print("밝기 ");
  Serial.print(level);
  Serial.print(" | 끔 ");
  Serial.print(v[0]);
  Serial.print("  R ");
  Serial.print(v[1]);
  Serial.print("  G ");
  Serial.print(v[2]);
  Serial.print("  B ");
  Serial.print(v[3]);
  Serial.print(" | 빼면 ");
  Serial.print(r);
  Serial.print(" ");
  Serial.print(g);
  Serial.print(" ");
  Serial.print(b);
  Serial.print("  합계 ");
  Serial.print(total);

  if (total > 0) {
    Serial.print(" | 비율 R ");
    Serial.print(r * 100L / total);
    Serial.print("%  G ");
    Serial.print(g * 100L / total);
    Serial.print("%  B ");
    Serial.print(b * 100L / total);
    Serial.print("%");
  }
  Serial.println();
}

// 빨강을 켠 순간과 끈 순간부터 5ms 마다 값을 찍는다 -> 조도센서 반응 시간
void response_test() {
  int level = map(analogRead(POT_PIN), 0, 1023, 20, 255);
  Serial.println("응답 시험 : 시간(ms), 값   [켤 때]");
  ring_fill(0, 0, 0);
  delay(500);

  unsigned long t0 = millis();
  ring_fill(level, 0, 0);
  for (int i = 0; i <= 60; i++) { // 300ms
    Serial.print(millis() - t0);
    Serial.print(", ");
    Serial.println(analogRead(CDS_PIN));
    delay(5);
  }

  Serial.println("[끌 때]");
  t0 = millis();
  ring_fill(0, 0, 0);
  for (int i = 0; i <= 60; i++) {
    Serial.print(millis() - t0);
    Serial.print(", ");
    Serial.println(analogRead(CDS_PIN));
    delay(5);
  }
  Serial.println("끝");
}

// 스위치는 간단히 폴링 (테스트용).  누르는 순간만 잡는다
bool pressed(int pin, bool &prev) {
  bool now = digitalRead(pin) == LOW;
  bool fell = now && !prev;
  prev = now;
  if (fell) {
    delay(30); // 채터링
  }
  return fell;
}

bool p1 = false, p2 = false, p3 = false;
bool auto_mode = false;
unsigned long last_auto = 0;

void setup() {
  Serial.begin(9600);
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(SW3_PIN, INPUT_PULLUP);
  ring.begin();
  ring_fill(0, 0, 0);
  Serial.println("카멜레온 테스트 : SW1 측정, SW2 응답 시험, SW3 자동 측정 켜기/끄기");
}

void loop() {
  if (pressed(SW1_PIN, p1)) {
    measure_once();
  }
  if (pressed(SW2_PIN, p2)) {
    response_test();
  }
  if (pressed(SW3_PIN, p3)) {
    auto_mode = !auto_mode;
    Serial.println(auto_mode ? "자동 측정 켬" : "자동 측정 끔");
  }
  if (auto_mode && millis() - last_auto >= 1500) {
    last_auto = millis();
    measure_once();
  }
}
