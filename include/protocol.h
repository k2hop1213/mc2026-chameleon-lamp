/*
  카멜레온 무드등 UART 프로토콜 번호   (명세서 : docs/protocol.md)

  9600bps 8N1
  | STX(0x02) | CMD | LEN | DATA x LEN | SUM | ETX(0x03) |      SUM = CMD + LEN + DATA 의 하위 8비트
  PC 프로그램(pc/protocol.js)도 같은 번호를 쓴다.
*/

#pragma once

#include <Arduino.h>

const byte STX = 0x02;
const byte ETX = 0x03;
const byte MAX_DATA = 16;             // DATA 버퍼 크기
const unsigned long RX_TIMEOUT = 100; // 패킷 도중 기다리는 시간 (ms)

// ── PC -> UNO 명령 (11개) ──────────────────────────
const byte CMD_PING = 0x10;       // LEN 0                    -> ACK
const byte CMD_PREPARE = 0x11;    // LEN 0  측정 준비         -> ACK, EVENT 4
const byte CMD_FINISH = 0x12;     // LEN 0  평소로            -> ACK, EVENT 5
const byte CMD_MEASURE = 0x13;    // LEN 0  (준비 단계)       -> ACK, RESULT (물체 없으면 ERROR 8)
const byte CMD_CALIBRATE = 0x14;  // LEN 1  (준비 단계) 0 검정 / 1 흰색 -> ACK, CAL, EVENT 6 또는 7
const byte CMD_SET_COLOR = 0x15;  // LEN 4  R G B W
const byte CMD_SET_BRIGHT = 0x16; // LEN 1  무드등 밝기 10 ~ 255
const byte CMD_SET_ARM = 0x17;    // LEN 1  팔 각도 (수동)          ARM_MEASURE ~ ARM_HIGH
const byte CMD_SET_CDS = 0x18;    // LEN 1  조도센서 높이 각도 (수동) CDS_UP ~ CDS_DOWN
const byte CMD_SET_TABLE = 0x19;  // LEN 1  진열대 속도 (수동)  0 = 멈춤, 90 ~ 255 (평소 단계에서만 돈다)
const byte CMD_AUTO = 0x1A;       // LEN 0  수동을 풀고 자동으로 (초음파 · 가변저항)

// ── UNO -> PC 응답 ─────────────────────────────────
const byte ACK_FLAG = 0x80;   // 성공 응답 = CMD | ACK_FLAG, LEN 0
const byte RSP_STATUS = 0x40; // 상태 (1초마다)   LEN 15
const byte RSP_RESULT = 0x41; // 측정 결과        LEN 10
const byte RSP_EVENT = 0x42;  // 일어난 일        LEN 1
const byte RSP_CAL = 0x43;    // 보정 값          LEN 7
const byte CMD_ERROR = 0xFF;  // 실패 응답        LEN 1 : 오류 번호

const byte STATUS_LEN = 15;
const byte RESULT_LEN = 10;
const byte CAL_LEN = 7;

// STATUS 의 flags 비트
const byte FLAG_HAND = 0x01;     // 손이 가까워 진열대 정지
const byte FLAG_OVERHEAT = 0x02; // 과열 (밝기 절반)
const byte FLAG_RELAY = 0x04;    // 릴레이 ON (진열대 회전 중)
const byte FLAG_CAL_NEW = 0x08;  // 방금 잰 보정 값을 쓰는 중 (코드에 옮겨 적어야 함)
const byte FLAG_MANUAL = 0x10;   // PC 가 모터를 하나 이상 직접 움직이는 중 (수동)

// 오류 번호
const byte ERR_LEN = 1;       // LEN 이 너무 큼
const byte ERR_ETX = 2;       // ETX 아님
const byte ERR_SUM = 3;       // SUM 틀림
const byte ERR_TIMEOUT = 4;   // 시간 초과 (잘린 패킷)
const byte ERR_CMD = 5;       // 없는 명령
const byte ERR_DATA_LEN = 6;  // 명령과 LEN 이 안 맞음
const byte ERR_VALUE = 7;     // 값 범위 밖
const byte ERR_NO_OBJECT = 8; // 물체 없음
const byte ERR_STAGE = 9;     // 지금 단계에서 할 수 없음 (준비 전 측정 · 보정, 준비 중 진열대 돌리기)

// 일어난 일 번호 (RSP_EVENT)
const byte EVT_SW1 = 1;        // SW1 눌림
const byte EVT_SW2 = 2;        // SW2 눌림
const byte EVT_SW3 = 3;        // SW3 눌림
const byte EVT_READY = 4;      // 측정 준비 완료
const byte EVT_NORMAL = 5;     // 평소로 돌아감
const byte EVT_CAL_OK = 6;     // 보정 성공
const byte EVT_CAL_FAIL = 7;   // 보정 실패 (흰색이 검정과 거의 같음)
const byte EVT_HAND_STOP = 8;  // 손 -> 진열대 정지
const byte EVT_HAND_CLEAR = 9; // 정지 풀림
const byte EVT_OVERHEAT = 10;  // 과열
