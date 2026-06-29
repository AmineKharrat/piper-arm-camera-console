#!/usr/bin/env python3
"""Raw GigE Vision (GVCP) probe for the Percipio GM461 — no vendor SDK, no Windows, no deps.

Proves where the camport3 "ReadMem 0x01500000 error ack 1006" failure actually comes from:
the camera answers discovery + bootstrap reads and serves its GenICam XML at the address it
ADVERTISES (First URL register), but returns GVCP status 0x03EE (=1006) at the legacy address
libtycam 3.6.75 reads. i.e. a firmware<->SDK version mismatch, not a locked camera.

Usage:  python3 gvcp_probe.py [camera_ip]      (default 192.168.7.10, host NIC 192.168.7.1)
"""
import socket
import struct
import sys

CAM = sys.argv[1] if len(sys.argv) > 1 else "192.168.7.10"
PORT = 3956
KEY = 0x42
DISCOVERY, READREG, READMEM = 0x0002, 0x0080, 0x0084
ACKNAME = {0x0003: "DISCOVERY_ACK", 0x0081: "READREG_ACK", 0x0085: "READMEM_ACK"}

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
try:
    s.bind(("192.168.7.1", 0))  # send from the camera-subnet NIC so replies route back
except OSError:
    pass
s.settimeout(1.5)
_rid = [0]


def xact(cmd, payload=b"", flags=0x01):
    _rid[0] = (_rid[0] % 0xFFFE) + 1
    s.sendto(struct.pack(">BBHHH", KEY, flags, cmd, len(payload), _rid[0]) + payload, (CAM, PORT))
    try:
        data, addr = s.recvfrom(2048)
    except socket.timeout:
        return None, None, b"", None
    st, ack, ln, _aid = struct.unpack(">HHHH", data[:8])
    return st, ack, data[8:8 + ln], addr


def rmem(addr, cnt):
    return xact(READMEM, struct.pack(">IHH", addr, 0, cnt))


def show(label, addr, cnt):
    st, _ack, body, _ = rmem(addr, cnt)
    if st is None:
        print("  %-20s @0x%08X -> TIMEOUT" % (label, addr)); return
    if st != 0:
        print("  %-20s @0x%08X -> ERROR status=0x%04X (%d)" % (label, addr, st, st)); return
    data = body[4:] if len(body) >= 4 else body
    txt = data.split(b"\x00", 1)[0]
    try:
        txt = txt.decode("ascii"); printable = txt.isprintable()
    except UnicodeDecodeError:
        printable = False
    print("  %-20s @0x%08X -> OK  %s" % (label, addr, repr(txt) if printable else data[:16].hex()))


def main():
    print("== GVCP probe of %s:%d (raw GigE Vision, no SDK) ==" % (CAM, PORT))
    st, ack, body, addr = xact(DISCOVERY)
    print("DISCOVERY -> %s status=0x%04X from %s"
          % (ACKNAME.get(ack, "TIMEOUT" if ack is None else hex(ack)), st or 0, addr))
    if body and len(body) >= 0xF8:
        man = body[0x48:0x68].split(b"\x00")[0].decode("ascii", "replace")
        mod = body[0x68:0x88].split(b"\x00")[0].decode("ascii", "replace")
        print("   manufacturer=%r model=%r" % (man, mod))
    print("\n-- bootstrap reads (standard, should work) --")
    st, _a, body, _ = xact(READREG, struct.pack(">I", 0x0000))
    print("  READREG Version @0x0000 -> status=0x%04X val=%s" % (st or 0, body.hex() if body else None))
    show("Manufacturer", 0x00000048, 32)
    show("Model", 0x00000068, 32)
    show("Device Version", 0x00000088, 32)   # firmware version
    show("GenICam XML URL", 0x00000200, 256)  # tells us where the XML really is
    print("\n-- GenICam XML at the ADVERTISED address (0x01C00000 per First URL) --")
    show("XML (expect 'PK..')", 0x01C00000, 16)
    print("\n-- the legacy address libtycam 3.6.75 reads (expect error 0x03EE=1006) --")
    show("Description@0x1500000", 0x01500000, 4)


if __name__ == "__main__":
    main()
