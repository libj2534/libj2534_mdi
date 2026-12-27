#!/usr/bin/env python3
"""Bench check of libj2534_mdi.so against a Trionic 7, read-only.

    make && python3 test_bench.py [listen] [can] [kline] [5baud] [swcan] [kw] [kw71] [kw82] [links]

Sends startCommunication, readECUIdentification, readDTCByStatus and
stopCommunication, nothing else. kw only checks the KW71 / KW81 / KW82 links and
their init, against the T7's OBD address, since the T7 speaks none of them.

links opens and closes a channel for every protocol that has not been on a car yet
and sends nothing.

kw71 and kw82 talk to a fake module on a MongoosePro GM II whose pin 7 and ground
are joined with the MDI's: openCDP's tools/kw71_ecu.py and kw82_ecu.py, looked for
in $OPENCDP or ~/devel/openCDP. Nothing else may be on that K-line.
"""
import ctypes as C
import os
import subprocess
import sys
import threading
import time
from collections import Counter

import test_fake as t
from test_fake import connect, filt, lib, msg, ok, setcfg

IDS = {0x90: "VIN", 0x91: "part number", 0x92: "hardware", 0x94: "software", 0x95: "software version", 0x97: "engine"}


def read(ch, ms):
    """One message, or None when the time is up."""
    m, n = t.Msg(), C.c_uint32(1)
    rc = lib.PassThruReadMsgs(ch, C.byref(m), C.byref(n), ms)
    if n.value:
        return bytes(m.data[:m.size]), m.rx, m.ts
    assert rc in (0x09, 0x10), "read: rc 0x%X %s" % (rc, t.err())


def listen(ch, seconds):
    seen, first, last, end = Counter(), None, None, time.monotonic() + seconds
    while time.monotonic() < end:
        if r := read(ch, 100):
            seen[r[0][:4].hex()] += 1
            first = first or r[2]
            last = r[2]
    span = (last - first) / 1e6 if seen else 0
    print("  %d frames in %.1f s, timestamps span %.2f s:" % (sum(seen.values()), seconds, span),
          {k[-3:]: v for k, v in sorted(seen.items())})


class T7:
    """KWP2000 in the T7's own CAN framing."""

    def __init__(self, ch):
        self.ch = ch

    def send(self, can_id, data):
        t.write(self.ch, msg(t.CAN, can_id.to_bytes(4, "big") + bytes(data).ljust(8, b"\0")), 100)

    def answer(self, can_id, ms=1000):
        end = time.monotonic() + ms / 1000
        while time.monotonic() < end:
            r = read(self.ch, 50)
            if r and not r[1] & 1 and int.from_bytes(r[0][:4], "big") == can_id:
                return r[0][4:]

    def request(self, *kwp):
        self.send(0x240, [0x40, 0xA1, len(kwp), *kwp])
        out = b""
        while True:
            f = self.answer(0x258)
            if f is None:
                return None
            self.send(0x266, [0x40, 0xA1, 0x3F, f[0] & 0xBF])
            out += f[2:]
            if not f[0] & 0x3F:
                return out[1:1 + out[0]]

    def start(self):
        self.send(0x220, [0x3F, 0x81, 0, 0x11, 2, 0x40, 0, 0])
        r = self.answer(0x238)
        if r:
            self.send(0x266, [0x40, 0xA1, 0x3F, r[0] & 0xBF])
        return r


def reads(request):
    for lid, name in IDS.items():
        t0 = time.monotonic()
        r = request(0x1A, lid)
        ms = (time.monotonic() - t0) * 1000
        print("  %-17s %6.1f ms " % (name, ms), r and (r[2:].decode("latin1") if r[0] == 0x5A else r.hex()))


def can():
    ch = connect(t.CAN)
    for i in (0x238, 0x258):
        filt(ch, t.PASS, "ffffffff", i.to_bytes(4, "big").hex())
    ecu = T7(ch)
    r = ecu.start()
    print("  startCommunication:", r and r.hex())
    if r:
        try:
            reads(ecu.request)
            r = ecu.request(0x18, 0x02, 0xFF, 0x00)
            print("  DTCs:", r and r.hex())
            t0, n = time.monotonic(), 0
            while time.monotonic() - t0 < 3:
                assert ecu.request(0x1A, 0x90)[0] == 0x5A
                n += 1
            print("  VIN read %d times in 3 s, %.2f ms each" % (n, 3000 / n))
        finally:
            r = ecu.request(0x82)
            print("  stopCommunication:", r and r.hex())
    ok(lib.PassThruDisconnect(ch))


def kwp_request(ch, *kwp):
    t.write(ch, msg(t.ISO14230, bytes([0x80 | len(kwp), 0x11, 0xF1, *kwp])), 1000)
    while r := read(ch, 1500):
        if not r[1] & 3:
            d = r[0]
            return d[3:] if d[0] & 0x3F else d[4:]


def kline():
    ch = connect(t.ISO14230, 0x1000, 10400)
    filt(ch, t.PASS, "00", "00", proto=t.ISO14230)
    out = t.Msg()
    rc = lib.PassThruIoctl(ch, t.FAST_INIT, C.byref(msg(t.ISO14230, "8111f181")), C.byref(out))
    print("  fast init: rc 0x%X" % rc, bytes(out.data[:out.size]).hex() if not rc else t.err())
    if not rc:
        reads(lambda *k: kwp_request(ch, *k))
        r = kwp_request(ch, 0x82)
        print("  stopCommunication:", r and r.hex())
    ok(lib.PassThruDisconnect(ch))


def five_baud():
    ch = connect(3, 0x1000, 10400)
    a, k = (C.c_uint8 * 1)(0x33), (C.c_uint8 * 2)()
    o = t.List(2, C.cast(k, C.c_void_p))
    rc = lib.PassThruIoctl(ch, t.FIVE_BAUD, C.byref(t.List(1, C.cast(a, C.c_void_p))), C.byref(o))
    print("  5 baud init 0x33: rc 0x%X" % rc, bytes(k).hex() if not rc else t.err())
    ok(lib.PassThruDisconnect(ch))


def kw():
    for name, proto in (("KW71", t.KW71_PS), ("KW81", t.KW81_PS), ("KW82", t.KW82_PS)):
        for pin in (7, 8):
            ch = connect(proto, baud=9600)
            a = (t.Sconfig * 1)((t.PINS, pin << 8))
            rc = lib.PassThruIoctl(ch, t.SET_CONFIG, C.byref(t.List(1, C.cast(a, C.c_void_p))), None)
            print("  %s pin %d: rc 0x%X" % (name, pin, rc), t.err() if rc else "")
            if not rc and pin == 7:
                print("    P1_MAX %d, P3_MIN %d, W1..W4 %s" % (t.getcfg(ch, 7), t.getcfg(ch, 10), [t.getcfg(ch, w) for w in (14, 15, 16, 17)]))
                filt(ch, t.PASS, "00", "00", proto=proto)
                for _ in range(2):
                    a, k, at = (C.c_uint8 * 1)(0x33), (C.c_uint8 * 2)(), time.monotonic()
                    o = t.List(2, C.cast(k, C.c_void_p))
                    rc = lib.PassThruIoctl(ch, t.FIVE_BAUD, C.byref(t.List(1, C.cast(a, C.c_void_p))), C.byref(o))
                    print("    init 0x33 in %.1f s: rc 0x%X" % (time.monotonic() - at, rc), t.err() if rc else "%s at %d baud" % (bytes(k).hex(), t.getcfg(ch, 1)))
                    while m := read(ch, 300):
                        print("    rx", m[0].hex())
                    time.sleep(6)  # the T7 drops an unused session after 5 s
            ok(lib.PassThruDisconnect(ch))


def links():
    for name, proto, baud, pins in (
        ("SCI_A_ENGINE", 7, 7812, 0), ("SCI_A_TRANS", 8, 7812, 0), ("SCI_B_ENGINE", 9, 7812, 0), ("SCI_B_TRANS", 10, 7812, 0),
        ("J2610", t.J2610_PS, 7812, 0x0607), ("J1708", t.J1708_PS, 9600, 0x070F), ("J1939", t.J1939_PS, 250000, 0x060E),
        ("UART_ECHO_BYTE", t.UART_ECHO_PS, 9600, 0x0700), ("HONDA_DIAGH", t.HONDA_PS, 9600, 0x0E00),
        ("KW1281", t.KW1281_PS, 9600, 0x0700), ("KW309", t.KW309_PS, 4800, 0x030F), ("DS2", t.DS2_PS, 9600, 0x0700),
        ("SDL", t.SDL_PS, 10400, 0x0900), ("SDL", t.SDL_PS, 10400, 0x0700), ("Fiat", t.FIAT_PS, 10400, 0x0700),
        ("Subaru", t.SUBARU_PS, 1953, 0x0D0C)):
        ch = C.c_uint32()
        rc = lib.PassThruConnect(1, proto, 0, baud, C.byref(ch))
        if not rc and pins:
            a = (t.Sconfig * 1)((t.PINS, pins))
            rc = lib.PassThruIoctl(ch, t.SET_CONFIG, C.byref(t.List(1, C.cast(a, C.c_void_p))), None)
        print("  %-15s %04X: rc 0x%X" % (name, pins, rc), t.err() if rc else "")
        if ch.value:
            ok(lib.PassThruDisconnect(ch))


def fake(tool):
    tools = os.path.join(os.environ.get("OPENCDP") or os.path.expanduser("~/devel/openCDP"), "tools")
    # The Mongoose hands bytes up 20 ms late, so the fakes need longer gaps between KW71 blocks than a car.
    run = ("import sys, time; sys.path.insert(0, %r); import %s as m\n"
           "if hasattr(m, 'send_block'):\n s = m.send_block; m.send_block = lambda *a: (time.sleep(0.1), s(*a))\n"
           "m.main()" % (tools, tool))
    p = subprocess.Popen([sys.executable, "-u", "-c", run], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    print("  fake:", p.stdout.readline().strip())
    p.log = []
    threading.Thread(target=lambda: [p.log.append(x.strip()) for x in p.stdout], daemon=True).start()
    return p


def kw_channel(proto, *cfg):
    ch = connect(proto, baud=9600)
    setcfg(ch, (t.PINS, 0x0700))
    filt(ch, t.PASS, "00", "00", proto=proto)
    setcfg(ch, *cfg)
    return ch


def kw_init(ch, addr):
    ok(lib.PassThruIoctl(ch, 8, None, None))  # CLEAR_RX_BUFFER
    a, k, at = (C.c_uint8 * 1)(addr), (C.c_uint8 * 2)(), time.monotonic()
    o = t.List(2, C.cast(k, C.c_void_p))
    rc = lib.PassThruIoctl(ch, t.FIVE_BAUD, C.byref(t.List(1, C.cast(a, C.c_void_p))), C.byref(o))
    print("  init %02X in %.1f s:" % (addr, time.monotonic() - at), t.err() if rc else bytes(k).hex() + (" at %d baud" % t.getcfg(ch, 1) if addr == 0x58 else ""))
    return not rc


def kw71():
    p = fake("kw71_ecu")
    ch = kw_channel(t.KW71_PS, (0x21, 1), (0x0E, 300), (0x0F, 20), (0x10, 20), (0x11, 25), (0x07, 200), (0x0A, 100), (0x0C, 0), (0x0D, 200))
    try:
        for _ in range(2):
            threading.Timer(0.4, lambda: (p.stdin.write("go\n"), p.stdin.flush())).start()
            if not kw_init(ch, 0x10):
                continue
            for i in range(7):
                m = read(ch, 1500)
                print("  rx", m and m[0].hex(" "))
                if not m:
                    break
                cnt = m[0][1] + 1 & 0xFF
                t.write(ch, msg(t.KW71_PS, bytes([4, cnt, 8, 1, 3]) if i == 5 else bytes([3, cnt, 9, 3])))
            time.sleep(3)
    finally:
        ok(lib.PassThruDisconnect(ch))
        p.terminate()
        print("  fake:", *p.log, sep="\n    ")


def kw82():
    p = fake("kw82_ecu")
    ch = kw_channel(t.KW82_PS, (0x21, 1), (0x0F, 500), (0x10, 500), (0x11, 25), (0x07, 4), (0x0A, 0), (0x0C, 0), (0x0B, 16), (0x0E, 500))
    try:
        for _ in range(2):
            if not kw_init(ch, 0x58):
                continue
            for req in ("02100012", "02120014", "02100012", "02120014"):
                n, got = Counter(), None
                at = time.monotonic()
                t.write(ch, msg(t.KW82_PS, req))
                want = 0xA0 if req[3] == "0" else 0xA2
                while time.monotonic() - at < 1.5:
                    m = read(ch, 200)
                    if m:
                        n[m[0][:2].hex() + "/%d" % len(m[0])] += 1
                        if m[0][1] == want and got is None and n.total() > 1:
                            got = time.monotonic() - at
                print("  tx", req, "->", "new block after %.0f ms" % (got * 1000) if got else "no answer", dict(n))
            time.sleep(6)
    finally:
        ok(lib.PassThruDisconnect(ch))
        p.terminate()
        print("  fake:", *p.log, sep="\n    ")


def main():
    want = sys.argv[1:] or ["listen", "can", "kline"]
    dev = C.c_uint32()
    ok(lib.PassThruOpen(None, C.byref(dev)))
    try:
        if "listen" in want:
            print("CAN 500k, listening")
            ch = connect(t.CAN)
            filt(ch, t.PASS, "00000000", "00000000")
            listen(ch, 3)
            ok(lib.PassThruDisconnect(ch))
        if "can" in want:
            print("Trionic 7 over CAN")
            can()
        if "swcan" in want:
            print("SW-CAN 33.3k, listening")
            ch = connect(t.SW_CAN_PS, baud=33333)
            setcfg(ch, (t.PINS, 0x0100))
            filt(ch, t.PASS, "00000000", "00000000", proto=t.SW_CAN_PS)
            listen(ch, 2)
            ok(lib.PassThruDisconnect(ch))
        if "kline" in want:
            print("Trionic 7 over the K-line")
            kline()
        if "5baud" in want:
            print("ISO9141, 5 baud init")
            five_baud()
        if "kw" in want:
            print("KW71 / KW81 / KW82")
            kw()
        if "links" in want:
            print("Links of the untested protocols")
            links()
        if "kw71" in want:
            print("KW71 against the fake Motronic")
            kw71()
        if "kw82" in want:
            print("KW82 against the fake airbag")
            kw82()
    finally:
        ok(lib.PassThruClose(1))


if __name__ == "__main__":
    main()
