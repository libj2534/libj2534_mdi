#!/usr/bin/env python3
"""Bench check of libj2534_mdi.so against a Trionic 7, read-only.

    make && python3 test_bench.py [listen] [can] [kline] [5baud] [swcan]

Sends startCommunication, readECUIdentification, readDTCByStatus and
stopCommunication, nothing else.
"""
import ctypes as C
import sys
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
    finally:
        ok(lib.PassThruClose(1))


if __name__ == "__main__":
    main()
