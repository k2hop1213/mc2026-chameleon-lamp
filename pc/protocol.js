/*
  카멜레온 무드등 UART 프로토콜 (PC 쪽)   — include/protocol.h 와 같은 번호
  | STX 0x02 | CMD | LEN | DATA x LEN | SUM | ETX 0x03 |    SUM = (CMD + LEN + DATA) & 0xFF
  브라우저(index.html)와 node(test_protocol.js) 양쪽에서 쓴다.
*/
(function (root) {
  const P = {
    STX: 0x02, ETX: 0x03, MAX_DATA: 16, TIMEOUT_MS: 100,

    CMD: { PING: 0x10, MEASURE: 0x13, CALIBRATE: 0x14,
           SET_COLOR: 0x15, SET_BRIGHT: 0x16,
           SET_ARM: 0x17, SET_CDS: 0x18, SET_TABLE: 0x19, AUTO: 0x1A, MANUAL: 0x1B },
    ACK_FLAG: 0x80,
    RSP: { STATUS: 0x40, RESULT: 0x41, EVENT: 0x42, CAL: 0x43, ERROR: 0xFF },
    STATUS_LEN: 15, RESULT_LEN: 10, CAL_LEN: 7,

    FLAG: { HAND: 0x01, OVERHEAT: 0x02, RELAY: 0x04, CAL_NEW: 0x08, MANUAL: 0x10, TABLE_OFF: 0x20 },

    // 모터 수동 조작 범위 — src/lamp/main.cpp "2. 설정값" 과 같게 (바꾸면 여기도)
    LIMIT: { ARM_MIN: 0, ARM_MAX: 65, CDS_MIN: 20, CDS_MAX: 160, TABLE_MIN: 90, BRIGHT_MIN: 10 },

    ERR_TEXT: {
      1: 'LEN 이 너무 큼', 2: '끝 바이트가 ETX 아님', 3: '체크섬 틀림', 4: '패킷 도중 시간 초과',
      5: '없는 명령', 6: '명령에 맞지 않는 LEN', 7: '값 범위 밖', 8: '물체 없음 / 너무 어두움',
      9: '조도센서 값 이상 (선 빠짐 · 포화) → 결과를 쓰지 않음',
    },
    EVT_TEXT: {
      1: 'SW1 눌림', 2: 'SW2 눌림', 3: 'SW3 눌림', 4: '팔 65도로 내림',
      5: '팔 끝까지 올림', 6: '보정 성공', 7: '보정 실패 (흰색이 검정과 거의 같음 또는 조도센서 이상)',
      8: '손 감지 → 진열대 정지, 손을 대고 있는 동안 팔이 움직임', 9: '손 뗌 → 팔 멈춤, 진열대 다시 회전', 10: '과열 → 밝기 절반',
      11: '진열대 버튼 → 켬', 12: '진열대 버튼 → 끔',
    },
  };

  // 패킷 만들기 (CMD · DATA 는 0 ~ 255 정수만)
  const isByte = (v) => Number.isInteger(v) && v >= 0 && v <= 255;
  P.build = function (cmd, data) {
    data = data || [];
    if (!isByte(cmd)) throw new Error('CMD 는 0 ~ 255 정수 : ' + cmd);
    if (data.length > P.MAX_DATA) throw new Error('DATA 가 너무 김');
    data.forEach((b, i) => { if (!isByte(b)) throw new Error(`DATA[${i}] 는 0 ~ 255 정수 : ${b}`); });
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

  // 보내기 전 검사 : 펌웨어 run_command 와 같은 규칙.  맞으면 null, 틀리면 이유 (보내지 않는다)
  // 펌웨어도 같은 검사를 해서 ERROR 6 / 7 로 답한다 (PC 를 거치지 않은 패킷도 막는다)
  const LEN = { 0x10: 0, 0x13: 0, 0x14: 1, 0x15: 4, 0x16: 1, 0x17: 1, 0x18: 1, 0x19: 1, 0x1A: 0, 0x1B: 0 };
  P.checkCmd = function (cmd, data) {
    data = data || [];
    const L = P.LIMIT, v = data[0];
    if (!(cmd in LEN)) return '없는 명령 0x' + Number(cmd).toString(16);
    if (data.length !== LEN[cmd]) return `DATA 는 ${LEN[cmd]}개여야 함 (${data.length}개)`;
    const bad = data.findIndex((b) => !isByte(b));
    if (bad >= 0) return `값 ${data[bad]} : 0 ~ 255 정수만`;
    switch (cmd) {
      case P.CMD.CALIBRATE: return v <= 1 ? null : '보정 종류는 0 (검정) 또는 1 (흰색)';
      case P.CMD.SET_BRIGHT: return v >= L.BRIGHT_MIN ? null : `밝기는 ${L.BRIGHT_MIN} ~ 255`;
      case P.CMD.SET_ARM: return v >= L.ARM_MIN && v <= L.ARM_MAX ? null : `팔 각도는 ${L.ARM_MIN} ~ ${L.ARM_MAX}`;
      case P.CMD.SET_CDS: return v >= L.CDS_MIN && v <= L.CDS_MAX ? null : `조도센서 높이는 ${L.CDS_MIN} ~ ${L.CDS_MAX}`;
      case P.CMD.SET_TABLE: return v === 0 || v >= L.TABLE_MIN ? null : `진열대 속도는 0 (멈춤) 또는 ${L.TABLE_MIN} ~ 255`;
    }
    return null;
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
      arm: d[7],
      duty: d[8],
      bright: d[9],
      target: d.slice(10, 14),
      cds: d[14],
    };
  };

  // 측정 결과 : 원시값 R G B, 무드등 색 R G B W
  P.decodeResult = function (d) {
    return { raw: [u16(d, 0), u16(d, 2), u16(d, 4)], rgbw: d.slice(6, 10) };
  };

  // 보정 값 : kind 0 검정 / 1 흰색, R G B
  P.decodeCal = function (d) {
    return { kind: d[0], rgb: [u16(d, 1), u16(d, 3), u16(d, 5)] };
  };

  P.hex = (bytes) => Array.from(bytes, (b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');

  if (typeof module !== 'undefined' && module.exports) module.exports = P;
  else root.Proto = P;
})(this);
