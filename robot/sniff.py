#!/usr/bin/env python3
"""Read-only: count CAN frames on can0 for a few seconds (confirm the arm is streaming)."""
import can, time
bus = can.interface.Bus(channel="can0", bustype="socketcan")
t0=time.time(); n=0; ids={}
while time.time()-t0 < 3.0:
    m = bus.recv(0.5)
    if m:
        n += 1; ids[m.arbitration_id] = ids.get(m.arbitration_id,0)+1
bus.shutdown()
print("total frames:", n)
if n==0:
    print(">> NO FRAMES - arm powered (24V)? CAN-H/L + 120ohm termination?")
else:
    print("unique CAN IDs:", ", ".join(f"0x{i:03X}" for i in sorted(ids)))
