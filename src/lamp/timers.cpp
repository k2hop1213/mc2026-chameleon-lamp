/*
  인터럽트와 타이머

  PCINT0  : 스위치 3개 짧게 / 길게         (2차시)
  Timer1  : 서보 2개, CTC 20ms             (10차시)
  Timer2  : 모터 PWM (D3) + 부저 (A2)      (6 · 11차시)
  Timer0  : millis() (Arduino 가 쓴다)
*/

#include <avr/interrupt.h>

#include "lamp.h"

// =============================================================
//  1. 스위치 : 핀 변화 인터럽트                      (2차시)
// =============================================================
const unsigned long LONG_MS = 800; // 이보다 오래 누르면 길게
const unsigned long BOUNCE_MS = 30; // 이보다 짧으면 채터링

volatile byte sw_event = 0; // 짧게 눌림  bit0 SW1, bit1 SW2, bit2 SW3
volatile byte sw_long = 0;  // 길게 눌림
volatile byte prev_pb = 0x1C;
volatile unsigned long sw_time[3]; // 누른 시각

ISR(PCINT0_vect) {
  byte now = PINB & 0x1C;
  byte fell = prev_pb & ~now; // 1 -> 0 : 눌림
  byte rose = ~prev_pb & now; // 0 -> 1 : 뗌
  prev_pb = now;

  for (byte i = 0; i < 3; i++) {
    byte mask = 0x04 << i;
    if (fell & mask) {
      sw_time[i] = millis();
    }
    if (rose & mask) {
      unsigned long held = millis() - sw_time[i];
      if (held >= LONG_MS) {
        sw_long |= (1 << i);
      } else if (held >= BOUNCE_MS) {
        sw_event |= (1 << i);
      }
    }
  }
}

// =============================================================
//  2. 서보 2개 : Timer1 CTC 20ms                   (10차시)
// =============================================================
// COMPA (0ms)   : 서보1 (A0) HIGH
// COMPB 1번째   : 서보1 LOW, 서보2 (D4) HIGH, OCR1B 를 서보2 끝 시각으로 옮김
// COMPB 2번째   : 서보2 LOW
const unsigned int PULSE_MIN = 500;  //   0도 (us)
const unsigned int PULSE_MAX = 2400; // 180도 (us)

volatile unsigned int pulse_ticks[2] = {PULSE_MIN * 2, PULSE_MIN * 2}; // 1us = 2칸
volatile byte servo_turn = 0; // 지금 펄스를 내는 서보 (2 = 둘 다 끝)
volatile bool pulse_done = false;
volatile unsigned long pulse_end = 0;

ISR(TIMER1_COMPA_vect) {
  PORTC |= (1 << PORTC0);
  servo_turn = 0;
  OCR1B = pulse_ticks[0];
}

ISR(TIMER1_COMPB_vect) {
  if (servo_turn == 0) {
    PORTC &= ~(1 << PORTC0);
    PORTD |= (1 << PORTD4);
    OCR1B = pulse_ticks[0] + pulse_ticks[1];
    servo_turn = 1;
  } else if (servo_turn == 1) {
    PORTD &= ~(1 << PORTD4);
    servo_turn = 2;
    pulse_done = true;
    pulse_end = millis();
  }
}

void servo_begin() {
  DDRC |= (1 << DDC0);
  DDRD |= (1 << DDD4);

  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11); // CTC, 8분주
  TCNT1 = 0;
  OCR1A = 39999; // 20ms
  OCR1B = pulse_ticks[0];
  TIFR1 = (1 << OCF1A) | (1 << OCF1B);
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);
  interrupts();
}

void servo_write(byte n, int angle) { // n : 0 = 서보1 (조도센서), 1 = 서보2 (팔)
  unsigned int us = PULSE_MIN + (long)angle * (PULSE_MAX - PULSE_MIN) / 180;
  noInterrupts(); // 2바이트 값
  pulse_ticks[n] = us * 2;
  interrupts();
}

// NeoPixel 전송 · DHT22 읽기는 인터럽트를 잠깐 끈다.
// 서보 펄스가 끝나고 8ms 안에만 하면 다음 펄스와 겹치지 않는다.
bool quiet_time() {
  noInterrupts();
  bool ok = pulse_done && (millis() - pulse_end < 8);
  interrupts();
  return ok;
}

void quiet_used() {
  pulse_done = false;
}

// =============================================================
//  3. Timer2 : 모터 PWM + 부저                   (6 · 11차시)
// =============================================================
// Fast PWM, 8분주 -> 16MHz / (8 x 256) = 7812.5Hz
// 부저 : 오버플로마다 세어서 half 번째에 A2 를 뒤집는다 -> 7812.5 / (2 x half) Hz
volatile byte note_half = 0; // 0 = 소리 없음
volatile byte note_count = 0;
volatile unsigned int note_left = 0; // 남은 오버플로 수 (소리 길이)

ISR(TIMER2_OVF_vect) {
  if (note_half == 0) {
    return;
  }
  if (++note_count >= note_half) {
    note_count = 0;
    PORTC ^= (1 << PORTC2);
  }
  if (--note_left == 0) {
    note_half = 0;
    PORTC &= ~(1 << PORTC2);
  }
}

void timer2_init() {
  DDRD |= (1 << DDD3);                  // PWMA
  DDRC |= (1 << DDC2);                  // 부저
  TCCR2A = (1 << WGM21) | (1 << WGM20); // Fast PWM
  TCCR2B = (1 << CS21);                 // 8분주
  TIMSK2 = (1 << TOIE2);                // 오버플로 인터럽트
}

void set_duty(byte duty) { // 0 ~ 255
  if (duty == 0) {          // Fast PWM 은 0 이어도 잠깐 켜지므로 핀을 떼어 낸다
    TCCR2A &= ~(1 << COM2B1);
    PORTD &= ~(1 << PORTD3);
  } else {
    OCR2B = duty;
    TCCR2A |= (1 << COM2B1);
  }
}

// half : 3 = 1302Hz, 4 = 977Hz, 5 = 781Hz, 6 = 651Hz, 7 = 558Hz, 8 = 488Hz, 16 = 244Hz
void play(byte half, unsigned int ms) {
  noInterrupts();
  note_left = (unsigned long)ms * 7812 / 1000;
  note_count = 0;
  note_half = half;
  interrupts();
}
