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
const bad = P.build(P.CMD.SET_MODE, [1]); bad[4] ^= 0x55;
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
parser.feed([0x55, 0xAA, ...P.build(P.CMD.GET_STATUS)], 1000);
check('garbage', got.length === 1 && got[0][0] === 0x11);

// 7. STATUS 해석
const st = P.decodeStatus([0x00, 0xF5, 45, 0x00, 0x32, 0x89, 1, 120, 10, 20, 30, 0, 200, 3, 120, 0]);
check('status', st.temp === 24.5 && st.humi === 45 && st.cm === 50 && st.mode === 1 && st.bright === 200 &&
  st.ready && st.nextWhite && st.arm === 120 && st.armFixed === 0 && (st.flags & P.FLAG.RECAL));
const st2 = P.decodeStatus([0x80, 0x00, 255, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 90, 0]);
check('status none', st2.temp === null && st2.humi === null && st2.cm === null && !st2.ready);
const st3 = P.decodeStatus([0xFF, 0xCE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
check('status minus', st3.temp === -5);

// 7-2. 가장 긴 패킷 (STATUS, DATA 16 = 최대)
got.length = 0; errs.length = 0;
parser.feed(P.build(P.RSP.STATUS, new Array(16).fill(0x03)), 2000);
check('max len', got.length === 1 && got[0][1].length === 16 && errs.length === 0);
parser.feed([0x02, 0x40, 17], 2000);
check('len too big', errs[0] === 'LEN 너무 큼: 17');

// 7-3. CAL 해석
const cl = P.decodeCal([1, 0x01, 0x2C, 0x00, 0xFA, 0x00, 0x05]);
check('cal', cl.kind === 1 && cl.rgb.join() === '300,250,5');

// 8. RESULT 해석
const r = P.decodeResult([0x01, 0x2C, 0, 50, 0, 10, 255, 40, 0, 0x00, 0x0F, 255, 30, 0, 0]);
check('result', r.raw.join() === '300,50,10' && r.hue === 15 && r.rgbw.join() === '255,30,0,0');

console.log(`ok ${ok}, fail ${fail}`);
process.exit(fail ? 1 : 0);
