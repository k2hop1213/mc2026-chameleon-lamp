/*
  카멜레온 무드등 UART 프로토콜 정의   (명세서 : docs/protocol.md)

  통신 설정 : 9600bps, 데이터 8비트, 패리티 없음, 스톱 1비트 (8N1)

  패킷 (양방향 같은 형식, 수업 5차시 형식)
    | STX 0x02 | CMD | LEN | DATA x LEN | SUM | ETX 0x03 |
    SUM = (CMD + LEN + DATA 전부) 의 하위 8비트
    LEN 은 0 ~ PROTO_MAX_DATA

  여러 바이트 숫자는 상위 바이트 먼저 (빅 엔디언)
  PC 프로그램(pc/protocol.js)도 같은 번호를 쓴다
*/

#pragma once

#include <Arduino.h>

const byte PROTO_STX = 0x02;
const byte PROTO_ETX = 0x03;
const byte PROTO_MAX_DATA = 16;
const unsigned long PROTO_TIMEOUT_MS = 100; // 패킷 도중 이 시간 동안 안 오면 버린다

// ── PC -> UNO 명령 ───────────────────────────────
const byte CMD_PING = 0x10;        // LEN 0                       -> ACK
const byte CMD_GET_STATUS = 0x11;  // LEN 0                       -> STATUS
const byte CMD_MEASURE = 0x12;     // LEN 0  (준비 상태에서만)     -> ACK, 측정 후 RESULT (물체 없으면 ERROR 8)
const byte CMD_PREPARE = 0x13;     // LEN 0  측정 준비            -> ACK, EVENT 12
const byte CMD_SET_MODE = 0x14;    // LEN 1 : 0 복사 / 1 돌려 보기 / 2 숨쉬기
const byte CMD_SET_COLOR = 0x15;   // LEN 4 : R G B W (0 ~ 255)
const byte CMD_SAVE_SLOT = 0x16;   // LEN 0 : 지금 색을 저장 칸에
const byte CMD_SET_TURN = 0x17;    // LEN 2 : 켜기(0/1), 속도(0 = 가변저항 따름, 90 ~ 255 = 고정 듀티)
const byte CMD_SET_BRIGHT = 0x18;  // LEN 1 : 무드등 밝기 10 ~ 255
const byte CMD_FINISH = 0x19;      // LEN 0  측정 끝, 평소로       -> ACK, EVENT 13
const byte CMD_CAL_BLACK = 0x1A;   // LEN 0  (준비 상태에서만) 빈 받침대 = 검정 -> ACK, EVENT 14
const byte CMD_CAL_WHITE = 0x1B;   // LEN 0  (준비 상태에서만) 흰 종이 = 흰색   -> ACK, EVENT 4 또는 5
const byte CMD_SET_ARM = 0x1C;     // LEN 1 : 0 = 손 따라가기, ARM_LOW ~ ARM_HIGH = 고정 각도

// ── UNO -> PC 응답 · 알림 ─────────────────────────
const byte ACK_FLAG = 0x80;        // 성공 응답 : CMD | 0x80, LEN 0
const byte RSP_STATUS = 0x40;      // 상태 (1초마다, 요청할 때)       LEN 16
const byte RSP_RESULT = 0x41;      // 색 측정 결과                    LEN 15
const byte RSP_EVENT = 0x42;       // 사건 알림                       LEN 1
const byte RSP_ERROR = 0xFF;       // 실패 응답                       LEN 1 : 오류 번호

const byte STATUS_LEN = 16;
const byte RESULT_LEN = 15;

// STATUS 의 flags 비트
const byte FLAG_PERSON = 0x01;     // 사람 있음
const byte FLAG_HAND = 0x02;       // 손이 가까워 진열대 안전 정지
const byte FLAG_OVERHEAT = 0x04;   // 과열 (밝기 절반)
const byte FLAG_CAL_OK = 0x08;     // 보정 값 있음
const byte FLAG_RELAY = 0x10;      // 릴레이 ON (모터 전원)
const byte FLAG_MOTOR = 0x20;      // 진열대 회전 중
const byte FLAG_TURN_EN = 0x40;    // 진열대 켜기 설정
const byte FLAG_RECAL = 0x80;      // 온도가 바뀌어 다시 보정해야 함

// 오류 번호
const byte ERR_LEN = 1;            // LEN 이 PROTO_MAX_DATA 보다 큼
const byte ERR_ETX = 2;            // 끝 바이트가 ETX 아님
const byte ERR_SUM = 3;            // 체크섬 틀림
const byte ERR_TIMEOUT = 4;        // 패킷 도중 100ms 동안 안 옴
const byte ERR_CMD = 5;            // 없는 명령
const byte ERR_DATA_LEN = 6;       // 명령에 맞지 않는 LEN
const byte ERR_VALUE = 7;          // 값 범위 밖
const byte ERR_NO_OBJECT = 8;      // 측정했는데 물체가 없음 / 너무 어두움
const byte ERR_STATE = 9;          // 지금 단계에서 할 수 없음 (준비 전 측정 · 보정, 검정 보정 전 흰색 보정)

// 사건 번호 (RSP_EVENT)
const byte EVT_SW1 = 1;            // SW1 눌림
const byte EVT_SW2 = 2;            // SW2 눌림 → 모드 바꿈
const byte EVT_SW3 = 3;            // SW3 눌림 → 색 저장
const byte EVT_CAL_OK = 4;         // 흰색 보정 완료 (보정 끝)
const byte EVT_CAL_FAIL = 5;       // 흰색 보정 실패 (흰색 · 검정 차이 작음)
const byte EVT_HAND_STOP = 6;      // 손이 가까워 진열대 정지
const byte EVT_HAND_CLEAR = 7;     // 안전 정지 풀림
const byte EVT_ABSENT = 8;         // 사람 없음 → 꺼짐
const byte EVT_PRESENT = 9;        // 사람 옴 → 켜짐
const byte EVT_OVERHEAT = 10;      // 과열
const byte EVT_RECAL_NEED = 11;    // 온도가 3℃ 넘게 바뀜 → 다시 보정 필요
const byte EVT_READY = 12;         // 측정 준비 완료 (원뿔 통 · 슬리브를 끼운다)
const byte EVT_NORMAL = 13;        // 평소로 돌아감
const byte EVT_CAL_BLACK = 14;     // 검정 보정 완료 (다음 : 흰 종이)
