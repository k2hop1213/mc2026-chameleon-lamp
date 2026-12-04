/*
  PC 와 UART 통신                                       (4 · 5차시)

  | STX(0x02) | CMD | LEN | DATA x LEN | SUM | ETX(0x03) |   9600 8N1
  번호는 include/protocol.h, 명세는 docs/protocol.md
*/

#include "lamp.h"

// =============================================================
//  1. 보내기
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

// =============================================================
//  2. 받기 : 상태 기계 (FSM)
// =============================================================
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

// =============================================================
//  3. 명령 실행
// =============================================================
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

// loop() 에서 부른다
void uart_update() {
  rx_decode();
  if (ready) {
    run_command();
    ready = false;
  }
}
