# 카멜레온 무드등 : 시리얼 모니터에서 패킷을 풀어서 보여 주는 PlatformIO 필터
#
#   platformio.ini 의 [env:lamp] 에  monitor_filters = lamp, time
#   pio device monitor -e lamp      (VS Code 하단의 플러그 아이콘도 같다)
#
# 본체는 글자가 아니라 STX CMD LEN DATA SUM ETX 패킷을 보낸다 (docs/protocol.md).
# 이 필터가 패킷을 모아 한 줄씩 뜻으로 바꿔 찍는다.  펌웨어는 바꾸지 않는다.
# 명령 · 일어난 일 · 오류 이름은 include/protocol.h 의 주석을 그대로 읽어 온다.

import os
import re
import unicodedata

import serial

from platformio.public import DeviceMonitorFilterBase

STX, ETX = 0x02, 0x03
MAX_DATA = 16

# 색 (VS Code 터미널은 ANSI 색을 보여 준다)
GRAY, RED, GREEN, YELLOW, CYAN, RESET = "\033[90m", "\033[91m", "\033[92m", "\033[93m", "\033[96m", "\033[0m"

FLAGS = [
    (0x01, "손 정지"),
    (0x02, "과열"),
    (0x04, "진열대 회전"),
    (0x08, "새 보정값"),
    (0x10, "PC 수동"),
    (0x20, "진열대 꺼 둠 (D3)"),
]


def load_names():
    """include/protocol.h 에서 CMD_ / EVT_ / ERR_ 상수와 주석을 읽는다"""
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "include", "protocol.h")
    cmd, evt, err = {}, {}, {}
    pat = re.compile(r"const byte (CMD|EVT|ERR)_(\w+)\s*=\s*(0x[0-9A-Fa-f]+|\d+);\s*(?://\s*(.*))?")
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                m = pat.search(line)
                if not m:
                    continue
                kind, name, num, note = m.group(1), m.group(2), int(m.group(3), 0), (m.group(4) or "").strip()
                if kind == "CMD":
                    cmd[num] = name
                elif kind == "EVT":
                    evt[num] = note or name
                else:
                    err[num] = note or name
    except OSError:
        pass
    return cmd, evt, err


def u16(d, i):
    return (d[i] << 8) | d[i + 1]


class LampPackets(DeviceMonitorFilterBase):
    NAME = "lamp"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.cmd_names, self.evt_text, self.err_text = load_names()
        self.state = "stx"
        self.cmd = self.length = self.sum = 0
        self.data = []

    def set_running_terminal(self, terminal):
        # 바이트 0x80 ~ 0xFF 를 그대로 받도록 (hexlify 필터와 같은 방법)
        if terminal.input_encoding == "UTF-8":
            terminal.set_rx_encoding("Latin-1")
        super().set_running_terminal(terminal)

    # ── 바이트를 모아 패킷으로 (pc/protocol.js 의 파서와 같은 순서) ──
    def rx(self, text):
        out = ""
        for ch in serial.iterbytes(text):
            c = ord(ch) & 0xFF
            if self.state == "stx":
                if c == STX:
                    self.state = "cmd"
            elif self.state == "cmd":
                self.cmd, self.sum, self.state = c, c, "len"
            elif self.state == "len":
                self.length, self.data = c, []
                self.sum = (self.sum + c) & 0xFF
                if c > MAX_DATA:
                    out += self.line(RED, "!! 잘못된 패킷", "LEN %d (16 보다 큼)" % c)
                    self.state = "stx"
                else:
                    self.state = "sum" if c == 0 else "data"
            elif self.state == "data":
                self.data.append(c)
                self.sum = (self.sum + c) & 0xFF
                if len(self.data) == self.length:
                    self.state = "sum"
            elif self.state == "sum":
                if c == self.sum:
                    self.state = "etx"
                else:
                    out += self.line(RED, "!! 체크섬 틀림", self.hex())
                    self.state = "stx"
            elif self.state == "etx":
                if c == ETX:
                    out += self.describe(self.cmd, self.data)
                else:
                    out += self.line(RED, "!! ETX 아님", self.hex())
                self.state = "stx"
        return out

    def hex(self):
        b = [STX, self.cmd, self.length] + self.data
        return " ".join("%02X" % x for x in b)

    @staticmethod
    def line(color, title, body):
        # 한글은 칸 2개를 차지하므로 화면 폭으로 맞춘다
        width = sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in title)
        return "%s%s%s%s %s\n" % (color, title, " " * max(10 - width, 1), RESET, body)

    # ── 패킷 -> 한 줄 ──
    def describe(self, cmd, d):
        if cmd == 0x40 and len(d) == 15:
            return self.status(d)
        if cmd == 0x41 and len(d) == 10:
            raw = "R %d  G %d  B %d" % (u16(d, 0), u16(d, 2), u16(d, 4))
            return self.line(GREEN, "측정 결과", "원시값 %s  ->  무드등 %s" % (raw, self.rgbw(d[6:10])))
        if cmd == 0x43 and len(d) == 7:
            kind = "흰 기준 (SW2)" if d[0] == 1 else "빈 받침대 (SW3)"
            return self.line(GREEN, "보정 값", "%s  R %d  G %d  B %d   <- 코드 3. 보정 기준값 에 옮겨 적기"
                             % (kind, u16(d, 1), u16(d, 3), u16(d, 5)))
        if cmd == 0x42 and len(d) == 1:
            return self.line(YELLOW, "일어난 일", "%d : %s" % (d[0], self.evt_text.get(d[0], "?")))
        if cmd == 0xFF and len(d) == 1:
            return self.line(RED, "오류", "%d : %s" % (d[0], self.err_text.get(d[0], "?")))
        if cmd & 0x80:
            return self.line(CYAN, "ACK", self.cmd_names.get(cmd & 0x7F, "0x%02X" % (cmd & 0x7F)))
        return self.line(GRAY, "모르는 패킷", self.hex())

    @staticmethod
    def rgbw(c):
        return "R %3d  G %3d  B %3d  W %3d" % tuple(c)

    def status(self, d):
        t = u16(d, 0)
        if t == 0x8000:
            temp = "온도 --"
        else:
            if t & 0x8000:
                t -= 0x10000
            temp = "%.1f℃" % (t / 10)
        humi = "--" if d[2] == 255 else "%d%%" % d[2]
        cm = u16(d, 3)
        dist = "150cm 밖" if cm in (0xFFFF, 999) else "%dcm" % cm
        flags = [name for bit, name in FLAGS if d[5] & bit]
        duty = "멈춤" if d[8] == 0 else str(d[8])
        body = "%s %s | 거리 %-8s | 팔 %2d°  CdS %3d° | 진열대 %-4s | 링 %s  밝기 %3d" % (
            temp, humi, dist, d[7], d[14], duty, self.rgbw(d[10:14]), d[9])
        if flags:
            body += "  [" + ", ".join(flags) + "]"
        return self.line(GRAY, "상태", body)
