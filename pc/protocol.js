/*
  카멜레온 무드등 UART 프로토콜 (PC 쪽)   — include/protocol.h 와 같은 번호
  | STX 0x02 | CMD | LEN | DATA x LEN | SUM | ETX 0x03 |    SUM = (CMD + LEN + DATA) & 0xFF
  브라우저(index.html)와 node(test_protocol.js) 양쪽에서 쓴다.
*/
(function (root) {
  const P = {
    STX: 0x02, ETX: 0x03, MAX_DATA: 16, TIMEOUT_MS: 100,

    CMD: { PING: 0x10, GET_STATUS: 0x11, MEASURE: 0x12, PREPARE: 0x13, SET_MODE: 0x14,
           SET_COLOR: 0x15, SAVE_SLOT: 0x16, SET_TURN: 0x17, SET_BRIGHT: 0x18, FINISH: 0x19,
           CAL_BLACK: 0x1A, CAL_WHITE: 0x1B, SET_ARM: 0x1C },
    ARM_LOW: 100, ARM_HIGH: 150, // 펌웨어 ARM_LOW, ARM_HIGH 와 같게
    ACK_FLAG: 0x80,
    RSP: { STATUS: 0x40, RESULT: 0x41, EVENT: 0x42, CAL: 0x43, ERROR: 0xFF },
    STATUS_LEN: 16, RESULT_LEN: 15, CAL_LEN: 7,

    FLAG: { PERSON: 0x01, HAND: 0x02, OVERHEAT: 0x04, CAL_NEW: 0x08, RELAY: 0x10, MOTOR: 0x20, TURN_EN: 0x40, RECAL: 0x80 },

    ERR_TEXT: {
      1: 'LEN 이 너무 큼', 2: '끝 바이트가 ETX 아님', 3: '체크섬 틀림', 4: '패킷 도중 시간 초과',
      5: '없는 명령', 6: '명령에 맞지 않는 LEN', 7: '값 범위 밖', 8: '물체 없음 / 너무 어두움', 9: '지금 단계에서 할 수 없음 (측정 준비 먼저)',
    },
    EVT_TEXT: {
      1: 'SW1 눌림', 2: 'SW2 눌림 → 모드 변경', 3: 'SW3 눌림 → 색 저장',
      4: '흰색 보정 완료 (보정 끝)', 5: '흰색 보정 실패 (흰색 · 검정 차이 작음)', 6: '손 감지 → 진열대 안전 정지',
      7: '안전 정지 해제', 8: '사람 없음 → 꺼짐', 9: '사람 감지 → 켜짐', 10: '과열 → 밝기 절반',
      11: '온도 3℃ 넘게 바뀜 → 다시 보정 필요', 12: '측정 준비 완료 → 원뿔 통 · 슬리브를 끼우세요',
      13: '평소로 돌아감', 14: '검정 보정 완료 → 흰 종이를 올리고 흰색 보정',
    },
    MODE_TEXT: ['복사', '돌려 보기', '숨쉬기'],
  };

  // 패킷 만들기
  P.build = function (cmd, data) {
    data = data || [];
    if (data.length > P.MAX_DATA) throw new Error('DATA 가 너무 김');
    let sum = (cmd + data.length) & 0xFF;
    for (const b of data) sum = (sum + b) & 0xFF;
    return Uint8Array.from([P.STX, cmd, data.length, ...data, sum, P.ETX]);
  };

  // 받기 상태 기계 (펌웨어 rx_decode 와 같은 모양)
  // onPacket(cmd, data), onError(text)
  P.Parser = function (onPacket, onError) {
    const S = { WAIT_STX: 0, GET_CMD: 1, GET_LEN: 2, GET_DATA: 3, GET_SUM: 4, WAIT_ETX: 5 };
    let state = S.WAIT_STX, cmd = 0, len = 0, sum = 0, data = [], last = 0;

    this.feed = function (bytes, now) {
      now = now === undefined ? Date.now() : now;
      for (const c of bytes) {
        if (state !== S.WAIT_STX && now - last > P.TIMEOUT_MS) {
          onError('수신 시간 초과 (패킷 버림)');
          state = S.WAIT_STX;
        }
        last = now;
        switch (state) {
          case S.WAIT_STX:
            if (c === P.STX) state = S.GET_CMD;
            break;
          case S.GET_CMD:
            cmd = c; sum = c; state = S.GET_LEN;
            break;
          case S.GET_LEN:
            len = c; sum = (sum + c) & 0xFF; data = [];
            if (len > P.MAX_DATA) { onError('LEN 너무 큼: ' + len); state = S.WAIT_STX; }
            else state = len === 0 ? S.GET_SUM : S.GET_DATA;
            break;
          case S.GET_DATA:
            data.push(c); sum = (sum + c) & 0xFF;
            if (data.length === len) state = S.GET_SUM;
            break;
          case S.GET_SUM:
            if (c === sum) state = S.WAIT_ETX;
            else { onError('체크섬 틀림'); state = S.WAIT_STX; }
            break;
          case S.WAIT_ETX:
            if (c === P.ETX) onPacket(cmd, data);
            else onError('ETX 아님');
            state = S.WAIT_STX;
            break;
        }
      }
    };
  };

  const u16 = (d, i) => (d[i] << 8) | d[i + 1];

  P.decodeStatus = function (d) {
    let t = u16(d, 0);
    if (t & 0x8000) t = t === 0x8000 ? null : t - 0x10000;
    const cm = u16(d, 3);
    return {
      temp: t === null ? null : t / 10,
      humi: d[2] === 255 ? null : d[2],
      cm: cm === 0xFFFF ? null : cm,
      flags: d[5],
      mode: d[6],
      duty: d[7],
      target: d.slice(8, 12),
      bright: d[12],
      ready: (d[13] & 1) === 1,
      nextWhite: (d[13] & 2) === 2,
      arm: d[14],
      armFixed: d[15],
    };
  };

  // 보정 값 : kind 0 검정 / 1 흰색, R G B
  P.decodeCal = function (d) {
    return { kind: d[0], rgb: [u16(d, 1), u16(d, 3), u16(d, 5)] };
  };

  P.decodeResult = function (d) {
    const hue = u16(d, 9);
    return {
      raw: [u16(d, 0), u16(d, 2), u16(d, 4)],
      norm: [d[6] / 255, d[7] / 255, d[8] / 255],
      hue: hue === 0xFFFF ? null : hue,
      rgbw: d.slice(11, 15),
    };
  };

  P.hex = (bytes) => Array.from(bytes, (b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');

  if (typeof module !== 'undefined' && module.exports) module.exports = P;
  else root.Proto = P;
})(this);
