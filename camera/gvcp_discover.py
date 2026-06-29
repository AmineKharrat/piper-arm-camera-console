#!/usr/bin/env python3
"""Find Percipio/GigE-Vision cameras on enp2s0 via GVCP broadcast (any IP)."""
import socket, fcntl, struct, time, sys
def iface_ip(ifn):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try: return socket.inet_ntoa(fcntl.ioctl(s.fileno(),0x8915,struct.pack('256s',ifn[:15].encode()))[20:24])
    except OSError: return None
bind=sys.argv[1] if len(sys.argv)>1 else (iface_ip("enp2s0") or "0.0.0.0")
print(f"binding to {bind}")
PKT=bytes([0x42,0x11,0x00,0x02,0x00,0x00,0x00,0x01])
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
s.bind((bind,0))
for dst in ("255.255.255.255",):
    try: s.sendto(PKT,(dst,3956))
    except OSError as e: print("send note",e)
s.settimeout(4.0); found=[]; t0=time.time()
while time.time()-t0<4.0:
    try: data,addr=s.recvfrom(2048)
    except socket.timeout: break
    found.append((addr,data))
s.close()
for addr,data in found:
    p=data[8:]
    def f(o,l):
        try: return p[o:o+l].split(b"\x00")[0].decode("ascii","replace")
        except: return ""
    ip=".".join(str(b) for b in p[0x24:0x28]) if len(p)>=0x28 else "?"
    print(f"CAMERA @ {addr[0]} | reports IP {ip} | model {f(0x68,32)} | serial {f(0xd8,16)}")
if not found: print("No camera replied")
