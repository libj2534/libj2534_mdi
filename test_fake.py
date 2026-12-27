#!/usr/bin/env python3
"""No-hardware check for libj2534_mdi.so: a fake MDI on a loopback address.

    make test

The fake parses every request down to the last byte, echoes transmitted
messages back like the real one, and starts its PDU server only when asked to.
"""
import ctypes as C
import os
import socket
import struct
import sys
import threading
import time

ADDR = os.environ.get("FAKE_ADDR", "127.0.0.77")
CAN, ISO15765, ISO14230, J1850PWM = 5, 6, 4, 2
CAN_PS, SW_CAN_PS, GM_UART_PS = 0x8004, 0x8008, 0x8009
KW71_PS, KW81_PS, KW82_PS = 0x10001, 0x10003, 0x10004
KW1281_PS, KW309_PS, DS2_PS, SDL_PS, FIAT_PS, SUBARU_PS = range(0x10005, 0x1000B)
UART_ECHO_PS, HONDA_PS, J1939_PS, J1708_PS, J2610_PS = 0x800A, 0x800B, 0x800C, 0x800D, 0x8006
PASS, BLOCK, FLOW = 1, 2, 3
GET_CONFIG, SET_CONFIG, READ_VBATT, FIVE_BAUD, FAST_INIT = 1, 2, 3, 4, 5
CLEAR_FILTERS, ADD_FUNCT, SW_HS, SW_NS = 10, 12, 0x8000, 0x8001
LOOPBACK, NODE_ADDRESS, PINS, SPEEDCHANGE, HS_RATE = 3, 4, 0x8001, 0x8011, 0x8010
U32, BYTES = 0x105, 0x107
CH_IN_USE, NO_FC = 0x14, 0x17


def W(*v):
    return struct.pack("<%dI" % len(v), *[x & 0xFFFFFFFF for x in v])


def blob(b):
    return W(len(b)) + b


class Body:
    def __init__(self, b):
        self.b, self.at = b, 0

    def raw(self, n):
        assert self.at + n <= len(self.b), "request cut short"
        self.at += n
        return self.b[self.at - n:self.at]

    def u8(self):
        return self.raw(1)[0]

    def u(self, n=None):
        v = struct.unpack("<%dI" % (n or 1), self.raw(4 * (n or 1)))
        return v if n else v[0]

    def blob(self):
        return self.raw(self.u())

    def param(self):
        """item type, id, value type, class, present, value"""
        assert self.u() == 0x1200
        pid, typ, cls = self.u(3)
        assert self.u8() == 1
        if typ == U32:
            return pid, cls, self.u()
        size, used = self.u(2)
        return pid, cls, self.raw(size)[:used]


class Link:
    def __init__(self):
        self.params, self.filters, self.table, self.prims, self.up = {}, [], [], [], False


class Fake:
    def __init__(self):
        self.links, self.log, self.errors, self.refuse = {}, [], [], set()
        self.ev = None
        self.beats = 0
        self.mute = False  # never report transmissions as done
        self.vpp = None
        self.release = []
        self.todo = threading.local()
        self.listen(9000)
        self.listen(9002)

    def listen(self, port):
        s = socket.create_server((ADDR, port))
        threading.Thread(target=self.accept, args=(s, port), daemon=True).start()

    def accept(self, s, port):
        while True:
            c, _ = s.accept()
            threading.Thread(target=self.serve, args=(c, port), daemon=True).start()

    def serve(self, c, port):
        f = c.makefile("rb")
        try:
            while len(h := f.read(8)) == 8:
                n, op = struct.unpack("<II", h)
                b = Body(f.read(n - 8))
                self.todo.f = None
                r = self.manage(op, b) if port != 10123 else self.pdu(op, b, c)
                assert b.at == len(b.b), "0x%X: %d bytes left over" % (op, len(b.b) - b.at)
                c.sendall(struct.pack("<II", len(r) + 8, 0x842 if op == 0x82E else op + 1) + r)
                if self.todo.f:
                    self.todo.f()
        except (ConnectionError, ValueError):
            pass
        except Exception as e:
            self.errors.append("%s: %r" % (port, e))
            c.close()

    def manage(self, op, b):
        self.log.append(op)
        if op == 0x82E:
            assert b.u() == 1
            return W(0, 0, 1, 0x841, 1, 0x85F, 2) + blob(b"2.5.33.78") + blob(b"33011D00")
        if op == 0x834:
            assert b.u() == 7
            b.blob(), b.u(), b.blob(), b.u(3), b.raw(2), b.u(2)
            return W(0, 0, 0x55)
        if op == 0x830:
            assert b.u(7) == (2, 0, 0x84B, 0, 1, 0, 2)
            kv = [(b.u(2), b.blob(), b.blob()) for _ in range(2)]
            assert [x[1:] for x in kv] == [(b"APP_NAME", b"PDU"), (b"COMMAND", b"START")]
            assert b.u() == 0x55
            self.todo.f = lambda: threading.Timer(0.3, self.listen, (10123,)).start()
            return W(0)
        if op == 0x836:
            assert b.u(3) == (1, 0x55, 0)
            return W(0)
        raise ValueError(op)

    def item(self, link, typ, token, body, batch=False):
        it = W(typ, typ, token, int(time.monotonic() * 1e6)) + b"\1" + body
        m = W(link, 1, typ) + it if batch else W(link) + it
        op = 0x863 if batch else {0x1300: 0x5E1, 0x1301: 0x5E1, 0x1302: 0x5DF, 0x1303: 0x5E3}[typ]
        if self.ev:
            self.ev.sendall(struct.pack("<II", len(m) + 8, op) + m)

    def result(self, link, token, data, flags=b"\0\0\0\0", unique=0xFFFFFFFE, hdr=None, batch=True):
        x = b"\0" if hdr is None else b"\1" + W(len(hdr), 0) + hdr
        self.item(link, 0x1300, token, blob(flags) + W(unique, 0x2534) + blob(b"\0\0\0\0") + W(0, 0) + x + blob(data), batch)

    def rx(self, data, **k):
        """A frame from the bus on the newest link."""
        link = max(self.links)
        self.result(link, 0x999, data, **k)

    def pdu(self, op, b, c):
        if op == 0x884:
            one, token, ms = b.u(3)
            if token:
                self.ev = c
            return W(0, 0, 0, 0x2222 + bool(token))
        if op == 0x886:
            self.release.append(b.u(2))
            return W(0)
        if op == 0x888:
            self.beats += 1
            return W(0)
        if op == 0x467:
            return self.ioctl(b)
        link = b.u()
        if op == 0x44F:
            assert link not in self.links
            l = self.links[link] = Link()
            assert b.u8() == 1
            l.bus, l.proto, n = b.u(3)
            l.pins = [b.u(2) for _ in range(n)]
            assert b.u() == 0xFFFFFFFE and b.u8() == 1 and b.blob() == b"\xA0\1\0\0"
            if l.pins[0][0] == 8:
                del self.links[link]
                return W(0x50)
            return W(0)
        l = self.links[link]
        if op == 0x451:
            del self.links[link]
        elif op in (0x45F, 0x461):
            l.up = op == 0x45F
        elif op == 0x459:
            typ, it = b.u(2)
            assert b.u8() == 1 and it == 0x1200
            pid, cls, v = b.param()
            assert (typ == BYTES) == isinstance(v, bytes)
            if pid in self.refuse or l.proto in (21, 23) and pid in (86, 127, 130, 134) or l.proto in (22, 24, 25) and pid == 86:
                return W(0x63)
            l.params[pid] = v
            self.log.append((pid, v))
        elif op == 0x457:
            pid = b.u()
            v = l.params.get(pid, {124: 10000, 131: 1000, 9: 10400}.get(pid, 200000))
            return W(0) + b"\1" + W(U32, 0x1200) + b"\0" + W(0x1200, pid, U32, 1) + b"\1" + W(v)
        elif op == 0x45D:
            assert b.u(2) == (0x1700, 0x1700)
            n = b.u()
            l.table = []
            for _ in range(n):
                unique, k = b.u(2)
                ps = {}
                for _ in range(k):
                    assert b.u() == U32
                    pid, cls, v = b.param()
                    assert cls == 6
                    ps[pid] = v
                l.table.append((unique, ps))
        elif op == 0x465:
            token = b.u()
            self.log.append(("cancel", token))
            self.todo.f = lambda: self.item(link, 0x1301, token, W(0x8013, 0))
        elif op == 0x463:
            token, typ = b.u(2)
            data = b.blob()
            assert b.u8() == 1
            ms, send, recv, temp = struct.unpack("<IiiI", b.raw(16))
            flags = b.blob()
            exp = []
            for _ in range(b.u()):
                t, acc, m = b.u(3)
                b.raw(2 * m)
                exp.append((t, acc, [b.u() for _ in range(b.u())]))
            p = dict(type=typ, data=data, ms=ms, send=send, recv=recv, temp=temp, flags=flags, exp=exp, token=token)
            l.prims.append(p)
            self.todo.f = lambda: self.finish(link, l, p)
        else:
            raise ValueError("opcode 0x%X" % op)
        return W(0)

    def finish(self, link, l, p):
        if p["type"] == 0x8001 and p["recv"]:
            if l.bus == 8 and l.proto != 4:
                l.params[9] = 8192
            if l.proto in (21, 23):
                self.result(link, p["token"], b"\x8f\x08", batch=False)
                self.result(link, p["token"], bytes.fromhex("0401f63103"), batch=False)
                return
            self.result(link, p["token"], bytes.fromhex("8f08" if l.params.get(86, 1) == 1 else "83f111c1ef8fc4"), batch=False)
        if p["type"] == 0x8004 and p["recv"] == 0 and p["send"] == 1 and not self.mute:
            if l.params.get(112):
                self.result(link, p["token"], p["data"], flags=bytes([0, 0, p["flags"][2] & 1, 1]))
        if p["recv"] != -1 and p["send"] != -1 and not (self.mute and p["type"] == 0x8004):
            self.item(link, 0x1301, p["token"], W(0x8012, 0))

    def ioctl(self, b):
        link, cmd = b.u(2)
        none = W(0, 0) + b"\0"
        if not b.u8():
            if cmd in (6, 8):
                assert link == 0xFFFFFFFF
                return W(0, 0) + b"\1" + W(0x1000, 0x1000, 0x1000) + b"\1" + W(12345 if cmd == 6 else 0)
            if cmd == 14:
                self.links[link].filters = []
            return none
        a = b.u(3)
        assert b.u8() == 1 and len(set(a)) == 1
        if cmd == 7:
            assert a[0] == 0x1001
            self.vpp = b.u(2)
        elif cmd == 12:
            assert a[0] == 0x1003
            self.links[link].filters = [(*b.u(3), b.raw(12), b.raw(12)) for _ in range(b.u())]
        else:
            raise ValueError("ioctl %d" % cmd)
        return none


class Msg(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ("proto", "rx", "tx", "ts", "size", "edi")] + [("data", C.c_uint8 * 4128)]


class Sconfig(C.Structure):
    _fields_ = [("p", C.c_uint32), ("v", C.c_uint32)]


class List(C.Structure):
    _fields_ = [("n", C.c_uint32), ("ptr", C.c_void_p)]


lib = C.CDLL(os.environ.get("MDI_LIB") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "libj2534_mdi.so"))


def err():
    e = C.create_string_buffer(80)
    lib.PassThruGetLastError(e)
    return e.value.decode()


def ok(rc, want=0):
    assert rc == want, "rc 0x%X, wanted 0x%X: %s" % (rc, want, err())


def msg(proto, data, tx=0):
    data = bytes.fromhex(data) if isinstance(data, str) else data
    m = Msg(proto=proto, tx=tx, size=len(data))
    m.data[:len(data)] = data
    return m


def connect(proto, flags=0, baud=500000, want=0):
    ch = C.c_uint32()
    ok(lib.PassThruConnect(1, proto, flags, baud, C.byref(ch)), want)
    return ch.value


def setcfg(ch, *kv, want=0):
    a = (Sconfig * len(kv))(*kv)
    ok(lib.PassThruIoctl(ch, SET_CONFIG, C.byref(List(len(kv), C.cast(a, C.c_void_p))), None), want)


def getcfg(ch, p):
    a = (Sconfig * 1)((p, 0))
    ok(lib.PassThruIoctl(ch, GET_CONFIG, C.byref(List(1, C.cast(a, C.c_void_p))), None))
    return a[0].v


def filt(ch, typ, mask, pat, fc=None, proto=CAN, tx=0, want=0):
    i = C.c_uint32()
    ok(lib.PassThruStartMsgFilter(ch, typ, C.byref(msg(proto, mask, tx)), C.byref(msg(proto, pat, tx)),
                                 C.byref(msg(proto, fc, tx)) if fc else None, C.byref(i)), want)
    return i.value


def write(ch, m, ms=500, want=0):
    n = C.c_uint32(1)
    ok(lib.PassThruWriteMsgs(ch, C.byref(m), C.byref(n), ms), want)


def read(ch, ms=500, want=0):
    m, n = Msg(), C.c_uint32(1)
    ok(lib.PassThruReadMsgs(ch, C.byref(m), C.byref(n), ms), want)
    return bytes(m.data[:m.size]), m.rx, m.proto


def main():
    fake = Fake()
    dev = C.c_uint32()
    link = lambda: fake.links[max(fake.links)]
    sent = lambda: [p for p in link().prims if p["type"] == 0x8004 and p["recv"] == 0]

    # open: starts the PDU server, then uses it
    ok(lib.PassThruOpen(ADDR.encode(), C.byref(dev)))
    assert 0x830 in fake.log
    ok(lib.PassThruOpen(ADDR.encode(), C.byref(dev)), 0x0E)
    v = [C.create_string_buffer(80) for _ in range(3)]
    ok(lib.PassThruReadVersion(1, *v))
    assert v[0].value == b"2.5.33.78" and v[2].value == b"04.04"
    mv = C.c_uint32()
    ok(lib.PassThruIoctl(1, READ_VBATT, None, C.byref(mv)))
    assert mv.value == 12345
    ok(lib.PassThruSetProgrammingVoltage(1, 12, 18000))
    assert fake.vpp == (18000, 12)
    ok(lib.PassThruSetProgrammingVoltage(1, 13, 18000), 0x13)
    ok(lib.PassThruSetProgrammingVoltage(1, 12, 0xFFFFFFFF))

    # CAN: no filter = nothing in the table, then pass filter, echo, 29 bit
    ch = connect(CAN)
    l = link()
    assert (l.bus, l.proto, l.pins, l.up) == (3, 6, [(6, 1), (14, 2)], True)
    assert l.table == [] and l.params[9] == 500000 and l.params[12] == 80
    assert [p["type"] for p in l.prims] == [0x8003, 0x8004, 0x8001]
    assert l.prims[1]["recv"] == -1 and l.prims[1]["exp"] == [(0, 0x2534, [])]
    connect(CAN, want=CH_IN_USE)
    f1 = filt(ch, PASS, "000007ff", "000007e8")
    assert l.table == [(0xFFFFFFFE, {})]
    assert l.filters == [(1, f1, 4, bytes.fromhex("000007ff").ljust(12, b"\0"), bytes.fromhex("000007e8").ljust(12, b"\0"))]
    read(ch, 0, 0x10)
    fake.rx(bytes.fromhex("000007e8037f3e11"))
    assert read(ch) == (bytes.fromhex("000007e8037f3e11"), 0, CAN)
    setcfg(ch, (LOOPBACK, 1))
    assert l.params[112] == 1 and getcfg(ch, LOOPBACK) == 1
    write(ch, msg(CAN, "18da10f1023e00", 0x100))
    assert sent()[-1]["flags"] == b"\0\0\1\0" and sent()[-1]["send"] == 1
    assert read(ch) == (bytes.fromhex("18da10f1023e00"), 0x101, CAN)
    write(ch, msg(ISO15765, "000007e0023e00"), want=0x15)
    write(ch, msg(CAN, "0000"), want=0x0A)
    fake.mute = True
    write(ch, msg(CAN, "000007e0023e00"), 100, want=0x09)
    assert fake.log[-1] == ("cancel", sent()[-1]["token"])
    fake.mute = False
    pid = C.c_uint32()
    ok(lib.PassThruStartPeriodicMsg(ch, C.byref(msg(CAN, "00000101fe013e")), C.byref(pid), 1000))
    assert (sent()[-1]["ms"], sent()[-1]["send"]) == (1000, -1)
    ok(lib.PassThruStopPeriodicMsg(ch, pid))
    assert fake.log[-1] == ("cancel", sent()[-1]["token"])
    ok(lib.PassThruStopMsgFilter(ch, f1))
    assert l.table == [] and l.filters == []
    setcfg(ch, (PINS, 0x030B), want=0x01)

    # second bus at the same time, on pins of its own; bad pins leave the channel usable
    ps = connect(CAN_PS, baud=33333)
    assert len(fake.links) == 1
    read(ps, 0, 0x13)
    setcfg(ps, (PINS, 0x0801), want=0x13)
    assert len(fake.links) == 1
    setcfg(ps, (PINS, 0x030B))
    assert link().pins == [(3, 1), (11, 2)] and len(fake.links) == 2
    setcfg(ps, (PINS, 0x030B), want=CH_IN_USE)
    ok(lib.PassThruDisconnect(ps))
    ok(lib.PassThruDisconnect(ch))
    assert not fake.links
    read(ch, 0, 0x02)

    # ISO15765
    ch = connect(ISO15765)
    l = link()
    assert l.proto == 36 and l.params[163] == 0xFFFF
    write(ch, msg(ISO15765, bytes.fromhex("000007e0") + bytes(20)), want=NO_FC)
    f = filt(ch, FLOW, "ffffffff", "000007e8", "000007e0", ISO15765, 0x40)
    assert l.table == [(0, {34: 0x7E8, 33: 0x35, 32: 0, 31: 0x7E0, 30: 0x35, 29: 0})]
    filt(ch, FLOW, "ffffffff", "000007e8", "000007e1", ISO15765, 0x40, want=0x18)
    setcfg(ch, (0x23, 0xF3), (0x1F, 20))
    assert l.params[163] == 300 and l.params[162] == 20
    write(ch, msg(ISO15765, bytes.fromhex("000007e0") + bytes(20), 0x40))
    assert sent()[-1]["flags"] == b"\x22\0\0\x40"
    fake.rx(b"", flags=b"\0\0\0\x02", hdr=bytes.fromhex("000007e8101449"))
    assert read(ch) == (bytes.fromhex("000007e8"), 2, ISO15765)
    fake.rx(bytes.fromhex("000007e8") + bytes(20))
    assert read(ch) == (bytes.fromhex("000007e8") + bytes(20), 0, ISO15765)
    fake.rx(b"", flags=b"\0\0\0\x09", hdr=bytes.fromhex("000007e0"))
    assert read(ch) == (bytes.fromhex("000007e0"), 9, ISO15765)
    ok(lib.PassThruIoctl(ch, CLEAR_FILTERS, None, None))
    assert l.table == []
    ok(lib.PassThruDisconnect(ch))

    # SW-CAN: high voltage wakeup, manual and automatic speed change
    ch = connect(SW_CAN_PS, baud=33333)
    setcfg(ch, (PINS, 0x0100))
    l = link()
    assert (l.bus, l.pins) == (14, [(1, 9)]) and l.params[25] == 0x20 and l.params[45] == 83333
    write(ch, msg(SW_CAN_PS, "00000100", 0x400))
    assert sent()[-1]["temp"] == 1 and sent()[-1]["flags"] == b"\x20\0\0\0" and l.params[166] == 1
    ok(lib.PassThruIoctl(ch, SW_HS, None, None))
    assert l.params[9] == 83333 and l.params[45] == 33333 and l.params[47] == 1000
    ok(lib.PassThruIoctl(ch, SW_NS, None, None))
    assert l.params[9] == 33333 and l.params[45] == 83333 and l.params[47] == 50
    setcfg(ch, (SPEEDCHANGE, 1))
    write(ch, msg(SW_CAN_PS, "00000101fe02a502"))
    assert l.params[44] == bytes.fromhex("00000101fe02a503") and l.params[43] == 1
    fake.rx(bytes.fromhex("00000101fe02a503"), flags=b"\0\4\0\1")
    while (r := read(ch))[1] & 0x20000 == 0:
        pass
    time.sleep(0.2)
    assert l.params[45] == 33333 and getcfg(ch, 1) == 83333
    assert l.params[44] == bytes.fromhex("00000101fe0120") and l.params[43] == 1
    fake.rx(bytes.fromhex("00000101fe0120"), flags=b"\0\4\0\1")
    while (r := read(ch))[1] & 0x40000 == 0:
        pass
    time.sleep(0.2)
    assert getcfg(ch, 1) == 33333 and l.params[43] == 0 and l.params[45] == 83333
    fake.rx(bytes.fromhex("00000101fe02a502"))
    read(ch)
    time.sleep(0.2)
    assert l.params[44] == bytes.fromhex("00000101fe02a503") and l.params[43] == 1
    ok(lib.PassThruDisconnect(ch))

    # K-line: fast and 5 baud init, checksums
    ch = connect(ISO14230, baud=10400)
    l = link()
    assert l.pins == [(7, 3), (15, 4)] and l.params[131] == 55000 and l.params[191] == 6
    assert 0x8001 not in [p["type"] for p in l.prims]
    filt(ch, PASS, "00", "00", proto=ISO14230)
    out = Msg()
    ok(lib.PassThruIoctl(ch, FAST_INIT, C.byref(msg(ISO14230, "8110f181")), C.byref(out)))
    p = l.prims[-1]
    assert p["type"] == 0x8001 and p["data"] == bytes.fromhex("8110f18103") and (p["send"], p["recv"]) == (1, 1)
    assert bytes(out.data[:out.size]) == bytes.fromhex("83f111c1ef8f")
    write(ch, msg(ISO14230, "8210f12101"))
    assert sent()[-1]["data"] == bytes.fromhex("8210f12101a5")
    fake.rx(bytes.fromhex("8280f1610155"))
    fake.rx(bytes.fromhex("8280f1610156"))
    assert read(ch) == (bytes.fromhex("8280f16101"), 0, ISO14230)
    read(ch, 0, 0x10)
    a, k = (C.c_uint8 * 1)(0x33), (C.c_uint8 * 2)()
    ko = List(2, C.cast(k, C.c_void_p))
    ok(lib.PassThruIoctl(ch, FIVE_BAUD, C.byref(List(1, C.cast(a, C.c_void_p))), C.byref(ko)))
    assert bytes(k) == b"\x8f\x08" and l.params[2] == 0x33 and l.params[86] == 1
    ok(lib.PassThruDisconnect(ch))

    # K-line only, no init: communication starts by itself on the first write
    ch = connect(ISO14230, 0x1000, 10400)
    assert link().pins == [(7, 3)]
    write(ch, msg(ISO14230, "8110f13e"))
    assert link().params[86] == 3 and link().prims[-2]["type"] == 0x8001
    ok(lib.PassThruDisconnect(ch))

    # KW71 / KW81 / KW82: whole blocks both ways, 5 baud init only, baud rate from the sync byte
    a, k = (C.c_uint8 * 1)(0x58), (C.c_uint8 * 2)()
    for proto, pdu, tx, rx in ((KW71_PS, 23, "03010903", "03020903"), (KW81_PS, 24, "0206f8", "02fb03"),
                               (KW82_PS, 25, "02100012", "03a20000a5"), (KW1281_PS, 21, "03010903", "03020903"),
                               (KW309_PS, 22, "02100012", "03a20000a5")):
        kw71 = proto in (KW71_PS, KW1281_PS)
        ch = connect(proto, 0 if kw71 else 0x1200, 9600)
        setcfg(ch, (PINS, 0x0700))
        l = link()
        assert (l.bus, l.proto, l.pins) == (8, pdu, [(7, 3)]) and 9 not in l.params and l.params[104] == 1
        assert 0x8001 not in [p["type"] for p in l.prims] and l.params[5] == 1
        assert l.params[169] == (2100000 if proto in (KW81_PS, KW82_PS) else 300000)
        assert (getcfg(ch, 0x07), getcfg(ch, 0x0A), getcfg(ch, 0x0F)) == (20, 2, 200)
        filt(ch, PASS, "00", "00", proto=proto)
        setcfg(ch, (0x07, 4), (0x0A, 0), (0x0C, 0), (0x0D, 40), (0x0E, 300), (0x0F, 20))
        assert (l.params[124], l.params[131], l.params[135], l.params[196]) == (2000, 0, 500 if kw71 else 0, 20000)
        assert getcfg(ch, 0x0D) == 40 and l.params.get(134) == (None if kw71 else 20000)
        write(ch, msg(proto, tx), want=0x07)
        ok(lib.PassThruIoctl(ch, FAST_INIT, None, None), 0x0F)
        for again in (False, True):
            ko = List(2, C.cast(k, C.c_void_p))
            ok(lib.PassThruIoctl(ch, FIVE_BAUD, C.byref(List(1, C.cast(a, C.c_void_p))), C.byref(ko)))
            assert bytes(k) == b"\x8f\x08" and l.params[2] == 0x58 and getcfg(ch, 1) == (9600 if kw71 else 8192)
            if kw71:
                assert read(ch) == (bytes.fromhex("0401f63103"), 0, proto)
                assert fake.log[-1] == ("cancel", link().prims[-2]["token"])
            assert (link() is l) != again
            l = link()
            assert l.filters and l.table and l.params[124] == 2000
            assert (l.prims[-1]["type"], l.prims[-1]["recv"], l.prims[-1]["send"]) == (0x8004, -1, 0)
        write(ch, msg(proto, tx))
        p = l.prims[-1]
        assert (p["data"], p["send"], p["recv"]) == (bytes.fromhex(tx), 1, -1)
        write(ch, msg(proto, tx + "00"), want=0x0A)
        fake.rx(bytes.fromhex(rx))
        assert read(ch) == (bytes.fromhex(rx), 0, proto)
        ok(lib.PassThruStartPeriodicMsg(ch, C.byref(msg(proto, tx)), C.byref(pid), 1000), 0x01)
        ok(lib.PassThruDisconnect(ch))

    ch = connect(3, 0x1200, 9600)
    setcfg(ch, (0x0B, 16))
    assert getcfg(ch, 0x0B) == 16
    ok(lib.PassThruDisconnect(ch))

    # UART_ECHO_BYTE runs on the KW71 engine with parameters of its own
    ch = connect(UART_ECHO_PS, 0x1200, 9600)
    setcfg(ch, (PINS, 0x0700))
    l = link()
    assert (l.bus, l.proto, l.pins) == (8, 23, [(7, 3)]) and l.params[5] == 1
    assert (l.params[194], l.params[196], l.params[201], l.params[131]) == (400000, 200000, 1000, 55000)
    setcfg(ch, (0x8028, 300), (0x802F, 0), (0x802D, 7))
    assert l.params[169] == 300000 and l.params[135] == 500 and getcfg(ch, 0x802D) == 7
    setcfg(ch, (0x0A, 1), want=0x01)
    ko = List(2, C.cast(k, C.c_void_p))
    ok(lib.PassThruIoctl(ch, FIVE_BAUD, C.byref(List(1, C.cast(a, C.c_void_p))), C.byref(ko)))
    write(ch, msg(UART_ECHO_PS, "03010903"))
    assert link().prims[-1]["recv"] == -1
    ok(lib.PassThruDisconnect(ch))

    # Honda: K-line with a two's complement checksum, no init needed
    ch = connect(HONDA_PS, 0x1000, 9600)
    setcfg(ch, (PINS, 0x0E00))
    l = link()
    assert (l.bus, l.proto, l.pins) == (8, 4, [(14, 9)])
    filt(ch, PASS, "00", "00", proto=HONDA_PS)
    write(ch, msg(HONDA_PS, "720571"))
    assert l.params[86] == 3 and sent()[-1]["data"] == bytes.fromhex("72057118")
    fake.rx(bytes.fromhex("020400f9"))
    fake.rx(bytes.fromhex("020400fa"))
    assert read(ch) == (bytes.fromhex("020400"), 0, HONDA_PS)
    read(ch, 0, 0x10)
    ok(lib.PassThruDisconnect(ch))

    # SCI: fixed pins, transmit flags, timing in ms
    ch = connect(7, 0, 7812)
    l = link()
    assert (l.bus, l.proto, l.pins) == (15, 41, [(6, 5), (7, 6)]) and l.params[172] == 20000 and l.params[174] == 50000
    setcfg(ch, (0x1C, 30))
    assert l.params[175] == 30000
    write(ch, msg(7, "14", 0xC00000))
    assert sent()[-1]["flags"] == b"\0\xC0\0\0"
    ok(lib.PassThruDisconnect(ch))

    # J1708: two's complement checksum, priority per message, no STARTCOMM
    ch = connect(J1708_PS, 0, 9600)
    setcfg(ch, (PINS, 0x070F))
    l = link()
    assert (l.bus, l.proto, l.pins) == (10, 33, [(7, 7), (15, 8)]) and 0x8001 not in [p["type"] for p in l.prims]
    filt(ch, PASS, "00", "00", proto=J1708_PS)
    write(ch, msg(J1708_PS, "ac00c4", 0x30000))
    assert sent()[-1]["data"] == bytes.fromhex("ac00c490") and sent()[-1]["temp"] == 1 and l.params[116] == 3
    write(ch, msg(J1708_PS, "ac00c4"))
    assert l.params[116] == 8
    fake.rx(bytes.fromhex("8054052701"))
    fake.rx(bytes.fromhex("8054052700"))
    assert read(ch) == (bytes.fromhex("80540527"), 0, J1708_PS)
    read(ch, 0, 0x10)
    ok(lib.PassThruDisconnect(ch))

    # J1939: destination byte, reassembled messages, address claim
    ch = connect(J1939_PS, 0x100, 250000)
    setcfg(ch, (PINS, 0x060E))
    l = link()
    assert (l.bus, l.proto, l.pins) == (13, 34, [(6, 1), (14, 2)]) and l.params[92] == 7
    filt(ch, PASS, "00ff000000", "00fe000000", proto=J1939_PS)
    filt(ch, PASS, "00ff0000ff", "00ef0000f9", proto=J1939_PS)
    filt(ch, BLOCK, "0000ff0000", "0000ee0000", proto=J1939_PS)
    assert all(x[0] == PASS and x[3] == bytes(12) for x in l.filters) and len(l.filters) == 3
    write(ch, msg(J1939_PS, "18ea00f900" + "ebfe00", 0x100))
    assert sent()[-1]["data"] == bytes.fromhex("18ea00f9ebfe00")
    write(ch, msg(J1939_PS, "18ea00f921" + "ebfe00", 0x100))
    assert sent()[-1]["data"] == bytes.fromhex("18ea21f9ebfe00")
    fake.rx(bytes.fromhex("18feee00" + "0011223344556677"))  # blocked
    fake.rx(bytes.fromhex("18ecff00" + "20090002ffebfe00"))  # transport protocol
    fake.rx(bytes.fromhex("18fef100" + "0011223344556677"))
    assert read(ch) == (bytes.fromhex("18fef100ff0011223344556677"), 0x100, J1939_PS)
    fake.rx(bytes.fromhex("1cecff00" + "ebfe00") + b"VIN-NUMBER*")  # BAM
    assert read(ch) == (bytes.fromhex("1cfeeb00ff") + b"VIN-NUMBER*", 0x100, J1939_PS)
    fake.rx(bytes.fromhex("1cecf900" + "00ef00") + bytes(9))  # to one address
    assert read(ch) == (bytes.fromhex("1ceff900f9") + bytes(9), 0x100, J1939_PS)
    long = msg(J1939_PS, bytes.fromhex("18feebf921") + bytes(9), 0x100)
    write(ch, long, want=0x10000)
    write(ch, msg(J1939_PS, "38feebf92100"), want=0x0A)
    name = (C.c_uint8 * 9)(0xF9, 5, 0, 0, 0, 0, 0, 0, 0x10)
    ok(lib.PassThruIoctl(ch, 0x8009, C.byref(List(9, C.cast(name, C.c_void_p))), None))
    assert link() is not l
    l = link()
    assert l.params[92] == 1 and l.params[95] == bytes(name)[1:] and l.params[98] == b"\xF9" and len(l.filters) == 3
    assert l.prims[-1]["type"] == 0x8001 and read(ch) == (b"\xF9", 0x10000, J1939_PS)
    write(ch, long)
    assert sent()[-1]["data"] == bytes.fromhex("18feebf9") + bytes(9) and l.params[101] == 0x21
    fake.rx(bytes.fromhex("18eefff9" + "0600000000000010"))  # higher NAME, ours stays
    read(ch, 50, 0x10)
    fake.rx(bytes.fromhex("18eefff9" + "0400000000000010"))
    assert read(ch) == (b"\xF9", 0x20000, J1939_PS)
    write(ch, long, want=0x10000)
    ok(lib.PassThruDisconnect(ch))

    # DS2: whole messages, each one says which address may answer
    ch = connect(DS2_PS, 0, 9600)
    setcfg(ch, (PINS, 0x0700))
    l = link()
    assert (l.bus, l.proto, l.pins) == (1, 1, [(7, 3)]) and l.params[183] == 0 and 191 not in l.params
    write(ch, msg(DS2_PS, "12040016"))
    p = l.prims[-1]
    assert (p["data"], p["recv"], p["temp"]) == (bytes.fromhex("12040016"), -1, 1) and l.params[139] == 0x12
    ok(lib.PassThruDisconnect(ch))

    # J1850PWM functional addressing
    ch = connect(J1850PWM, baud=41600)
    setcfg(ch, (NODE_ADDRESS, 0xF1))
    f = filt(ch, PASS, "ff0000", "610000", proto=J1850PWM)
    assert link().filters[0][3][:3] == b"\xff\xff\0" and link().filters[0][4][:3] == b"\x61\xf1\0"
    a = (C.c_uint8 * 1)(0x6B)
    ok(lib.PassThruIoctl(ch, ADD_FUNCT, C.byref(List(1, C.cast(a, C.c_void_p))), None))
    assert [x[4][1] for x in link().filters] == [0x6B, 0xF1]
    ok(lib.PassThruDisconnect(ch))

    # the rest connect on the right bus, protocol and pins
    for proto, pins, want in ((3, 0, (7, 37, [(7, 3), (15, 4)])), (1, 0, (12, 40, [(2, 7)])),
                              (0x800F, 0x0109, (4, 6, [(1, 1), (9, 2)])), (0x8010, 0x0109, (4, 36, [(1, 1), (9, 2)])),
                              (0x8007, 0x0100, (14, 36, [(1, 9)])), (GM_UART_PS, 0x0900, (16, 46, [(9, 9)])),
                              (8, 0, (15, 41, [(14, 5), (7, 6)])), (9, 0, (15, 41, [(12, 5), (7, 6)])),
                              (10, 0, (15, 41, [(9, 5), (15, 6)])), (J2610_PS, 0x0C07, (15, 41, [(12, 5), (7, 6)])),
                              (FIAT_PS, 0x030D, (7, 2, [(3, 3), (13, 4)])), (SDL_PS, 0x0900, (17, 42, [(9, 9)])),
                              (SDL_PS, 0x0700, (7, 42, [(7, 9)])), (SUBARU_PS, 0x0D0C, (18, 43, [(13, 5), (12, 6)]))):
        ch = connect(proto, baud=8192 if proto == GM_UART_PS else 10400)
        if pins:
            setcfg(ch, (PINS, pins))
        l = link()
        assert (l.bus, l.proto, l.pins) == want and l.up
        f = filt(ch, PASS, "00000000", "00000000", proto=proto)
        write(ch, msg(proto, "0000024101"))
        fake.rx(bytes.fromhex("0000064101" + "48"))
        assert read(ch)[2] == proto
        if proto == GM_UART_PS:
            ok(lib.PassThruIoctl(ch, 0x8003, C.byref(C.c_uint8(0x12)), None))
            assert l.params[10] == 0x12
        ok(lib.PassThruDisconnect(ch))

    # parameters the firmware does not know do not stop a connect
    fake.refuse = {166, 167, 177, 163}
    ok(lib.PassThruDisconnect(connect(ISO15765)))
    fake.refuse = set()

    # unplugged in the middle of a read
    ch = connect(CAN)
    threading.Timer(0.2, lambda: fake.ev.shutdown(socket.SHUT_RDWR)).start()
    t = time.monotonic()
    read(ch, 5000, 0x08)
    assert time.monotonic() - t < 1
    lib.PassThruClose(1)

    # open again: the server is up already
    fake.log.clear()
    fake.links.clear()
    ok(lib.PassThruOpen(ADDR.encode(), C.byref(dev)))
    assert 0x830 not in fake.log
    beats = fake.beats
    time.sleep(2.3)
    assert fake.beats >= beats + 2
    connect(CAN)
    ok(lib.PassThruClose(1))
    assert not fake.links and fake.release
    ok(lib.PassThruOpen(b"127.0.0.78", C.byref(dev)), 0x08)
    assert not fake.errors, fake.errors
    print("ok", flush=True)


if __name__ == "__main__":
    try:
        main()
    except BaseException:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        os._exit(1)
    os._exit(0)
