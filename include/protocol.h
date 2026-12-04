/*
  카멜레온 무드등 UART 프로토콜 번호   (명세서 : docs/protocol.md)

  9600bps 8N1
  | STX(0x02) | CMD | LEN | DATA x LEN | SUM | ETX(0x03) |      SUM = CMD + LEN + DATA 의 하위 8비트
  보내기도 형식이 같다 (5차시 프로토콜 연습과 같은 형식).  여러 바이트 숫자는 상위 바이트 먼저.
  PC 프로그램(pc/protocol.js)도 같은 번호를 쓴다.
*/

#pragma once

#include <Arduino.h>

const byte STX = 0x02;
const byte ETX = 0x03;
const byte MAX_DATA = 16;             // DATA 버퍼 크기
const unsigned long RX_TIMEOUT = 100; // 패킷 도중 기다리는 시간 (ms)

// ── PC -> UNO 명령 ─────────────────────────────────
const byte CMD_PING = 0x10;       // LEN 0                     -> ACK
const byte CMD_GET_STATUS = 0x11; // LEN 0                     -> STATUS
const byte CMD_MEASURE = 0x12;    // LEN 0  (준비 단계에서만)   -> ACK, RESULT (물체 없으면 ERROR 8)
const byte CMD_PREPARE = 0x13;    // LEN 0  측정 준비          -> ACK, EVENT 12
const byte CMD_SET_MODE = 0x14;   // LEN 1  0 복사 / 1 돌려 보기 / 2 숨쉬기
const byte CMD_SET_COLOR = 0x15;  // LEN 4  R G B W
const byte CMD_SAVE_SLOT = 0x16;  // LEN 0  지금 색 저장
const byte CMD_SET_TURN = 0x17;   // LEN 2  켜기 0/1, 속도 0 = 가변저항 · 90 ~ 255 = 고정
const byte CMD_SET_BRIGHT = 0x18; // LEN 1  무드등 밝기 10 ~ 255
const byte CMD_FINISH = 0x19;     // LEN 0  평소로              -> ACK, EVENT 13
const byte CMD_CAL_BLACK = 0x1A;  // LEN 0  (준비) 빈 받침대    -> ACK, CAL, EVENT 14
const byte CMD_CAL_WHITE = 0x1B;  // LEN 0  (준비) 흰 종이      -> ACK, CAL, EVENT 4 또는 5
const byte CMD_SET_ARM = 0x1C;    // LEN 1  0 = 손 따라가기, 100 ~ 150 = 각도 고정

// ── UNO -> PC 응답 ─────────────────────────────────
const byte ACK_FLAG = 0x80;    // 성공 응답 = CMD | ACK_FLAG, LEN 0
const byte RSP_STATUS = 0x40;  // 상태 (1초마다)        LEN 16
const byte RSP_RESULT = 0x41;  // 색 측정 결과          LEN 15
const byte RSP_EVENT = 0x42;   // 일어난 일             LEN 1
const byte RSP_CAL = 0x43;     // 보정 값 (코드에 옮겨 적는다)  LEN 7 : 0 검정 / 1 흰색, R G B (각 2바이트)
const byte CMD_ERROR = 0xFF;   // 실패 응답             LEN 1 : 오류 번호

const byte STATUS_LEN = 16;
const byte RESULT_LEN = 15;
const byte CAL_LEN = 7;

// STATUS 의 flags 비트
const byte FLAG_PERSON = 0x01;   // 사람 있음
const byte FLAG_HAND = 0x02;     // 손이 가까워 진열대 정지
const byte FLAG_OVERHEAT = 0x04; // 과열
const byte FLAG_CAL_NEW = 0x08;  // 코드에 적힌 값이 아니라 방금 잰 보정 값을 쓰는 중
const byte FLAG_RELAY = 0x10;    // 릴레이 ON
const byte FLAG_MOTOR = 0x20;    // 진열대 회전 중
const byte FLAG_TURN_EN = 0x40;  // 진열대 켜기 설정
const byte FLAG_RECAL = 0x80;    // 온도가 바뀌어 다시 보정해야 함

// 오류 번호
const byte ERR_LEN = 1;       // LEN 이 너무 큼
const byte ERR_ETX = 2;       // ETX 아님
const byte ERR_SUM = 3;       // SUM 틀림
const byte ERR_TIMEOUT = 4;   // 시간 초과 (잘린 패킷)
const byte ERR_CMD = 5;       // 없는 명령
const byte ERR_DATA_LEN = 6;  // 명령과 LEN 이 안 맞음
const byte ERR_VALUE = 7;     // 값 범위 밖
const byte ERR_NO_OBJECT = 8; // 물체 없음
const byte ERR_STAGE = 9;     // 지금 단계에서 할 수 없음 (준비 전 측정 · 보정)

// 일어난 일 번호 (RSP_EVENT)
const byte EVT_SW1 = 1;         // SW1 눌림
const byte EVT_SW2 = 2;         // SW2 -> 모드
const byte EVT_SW3 = 3;         // SW3 -> 색 저장
const byte EVT_CAL_OK = 4;      // 흰색 보정 완료
const byte EVT_CAL_FAIL = 5;    // 흰색 보정 실패
const byte EVT_HAND_STOP = 6;   // 손 -> 진열대 정지
const byte EVT_HAND_CLEAR = 7;  // 정지 풀림
const byte EVT_ABSENT = 8;      // 사람 없음 -> 꺼짐
const byte EVT_PRESENT = 9;     // 사람 옴 -> 켜짐
const byte EVT_OVERHEAT = 10;   // 과열
const byte EVT_RECAL_NEED = 11; // 온도 3℃ 넘게 바뀜 -> 다시 보정
const byte EVT_READY = 12;      // 측정 준비 완료
const byte EVT_NORMAL = 13;     // 평소로 돌아감
const byte EVT_CAL_BLACK = 14;  // 검정 보정 완료
