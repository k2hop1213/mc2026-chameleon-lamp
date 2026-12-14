// PC 쪽 파서 시험 :  node pc/test_protocol.js
const P = require('./protocol.js');
let ok = 0, fail = 0;
function check(name, cond) {
  if (cond) ok++; else { fail++; console.log('FAIL', name); }
}

const got = [], errs = [];
const parser = new P.Parser((c, d) => got.push([c, d]), (e) => errs.push(e));

// 1. 만들고 다시 읽기
const ping = P.build(P.CMD.PING);
check('ping bytes', P.hex(ping) === '02 10 00 10 03');
parser.feed(ping, 0);
check('ping parsed', got.length === 1 && got[0][0] === 0x10 && got[0][1].length === 0);

// 2. DATA 안에 STX/ETX 값이 있어도 LEN 으로 끝을 안다
got.length = 0;
parser.feed(P.build(P.CMD.SET_COLOR, [0x02, 0x03, 0xFF, 0x00]), 0);
check('stx/etx in data', got.length === 1 && got[0][1].join() === '2,3,255,0');

// 3. 체크섬 틀림
got.length = 0; errs.length = 0;
const bad = P.build(P.CMD.CALIBRATE, [1]); bad[4] ^= 0x55;
parser.feed(bad, 0);
check('bad sum', got.length === 0 && errs[0] === '체크섬 틀림');

// 4. ETX 틀림
errs.length = 0;
const badEtx = P.build(P.CMD.PING); badEtx[4] = 0x00;
parser.feed(badEtx, 0);
check('bad etx', errs[0] === 'ETX 아님');

// 5. 잘린 패킷 뒤 시간 초과 -> 다음 패킷은 정상
got.length = 0; errs.length = 0;
parser.feed([0x02, 0x11], 0);
parser.feed(P.build(P.CMD.PING), 500);
check('timeout', errs[0].startsWith('수신 시간 초과') && got.length === 1);

// 6. 앞에 쓰레기 바이트
got.length = 0;
parser.feed([0x55, 0xAA, ...P.build(P.CMD.MEASURE)], 1000);
check('garbage', got.length === 1 && got[0][0] === 0x13);

// 7. 가장 긴 패킷 (DATA 16) 과 LEN 초과
got.length = 0; errs.length = 0;
parser.feed(P.build(P.RSP.STATUS, new Array(16).fill(0x03)), 2000);
check('max len', got.length === 1 && got[0][1].length === 16 && errs.length === 0);
parser.feed([0x02, 0x40, 17], 2000);
check('len too big', errs[0] === 'LEN 너무 큼: 17');

// 8. STATUS 해석
const st = P.decodeStatus([0x00, 0xF5, 45, 0x00, 0x32, 0x15, 1, 120, 150, 200, 10, 20, 30, 0, 160]);
check('status', st.temp === 24.5 && st.humi === 45 && st.cm === 50 && st.arm === 120 &&
  st.duty === 150 && st.bright === 200 && (st.flags & P.FLAG.RELAY) && st.target.join() === '10,20,30,0');
check('status cds/manual', st.cds === 160 && (st.flags & P.FLAG.MANUAL));
const st2 = P.decodeStatus([0x80, 0x00, 255, 0xFF, 0xFF, 0, 0, 90, 0, 200, 0, 0, 0, 0, 20]);
check('status none', st2.temp === null && st2.humi === null && st2.cm === null &&
  !(st2.flags & P.FLAG.MANUAL));
const st3 = P.decodeStatus([0xFF, 0xCE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
check('status minus', st3.temp === -5);

// 10. 모터 명령 패킷
check('set arm', P.hex(P.build(P.CMD.SET_ARM, [120])) === '02 17 01 78 90 03');
check('set table stop', P.hex(P.build(P.CMD.SET_TABLE, [0])) === '02 19 01 00 1A 03');
check('auto', P.hex(P.build(P.CMD.AUTO)) === '02 1A 00 1A 03');

// 9. CAL · RESULT 해석
const cl = P.decodeCal([1, 0x01, 0x2C, 0x00, 0xFA, 0x00, 0x05]);
check('cal', cl.kind === 1 && cl.rgb.join() === '300,250,5');
const r = P.decodeResult([0x01, 0x2C, 0, 50, 0, 10, 255, 40, 0, 0]);
check('result', r.raw.join() === '300,50,10' && r.rgbw.join() === '255,40,0,0');

// 11. 보내기 전 범위 검사 (펌웨어 run_command 와 같은 규칙)
const C = P.CMD;
check('chk ok', P.checkCmd(C.SET_ARM, [65]) === null && P.checkCmd(C.SET_TABLE, [0]) === null && P.checkCmd(C.PING, []) === null);
check('chk arm', P.checkCmd(C.SET_ARM, [66]) !== null);
check('chk cds', P.checkCmd(C.SET_CDS, [19]) !== null && P.checkCmd(C.SET_CDS, [161]) !== null && P.checkCmd(C.SET_CDS, [20]) === null);
check('chk table', P.checkCmd(C.SET_TABLE, [89]) !== null && P.checkCmd(C.SET_TABLE, [90]) === null);
check('chk bright', P.checkCmd(C.SET_BRIGHT, [9]) !== null && P.checkCmd(C.SET_BRIGHT, [10]) === null);
check('chk cal', P.checkCmd(C.CALIBRATE, [2]) !== null && P.checkCmd(C.CALIBRATE, [1]) === null);
check('chk len', P.checkCmd(C.SET_COLOR, [1, 2, 3]) !== null && P.checkCmd(C.PING, [0]) !== null);
check('chk byte', P.checkCmd(C.SET_COLOR, [1, 2, 3, 256]) !== null && P.checkCmd(C.SET_COLOR, [1, 2, 3, -1]) !== null && P.checkCmd(C.SET_COLOR, [1, 2, 3, 1.5]) !== null);
check('chk cmd', P.checkCmd(0x7E, []) !== null);
check('manual', P.hex(P.build(C.MANUAL)) === '02 1B 00 1B 03' && P.checkCmd(C.MANUAL, []) === null && P.checkCmd(C.MANUAL, [1]) !== null);
let threw = false; try { P.build(C.SET_ARM, [300]); } catch (e) { threw = true; }
check('build rejects 300', threw);

console.log(`ok ${ok}, fail ${fail}`);
process.exit(fail ? 1 : 0);
