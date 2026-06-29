#!/usr/bin/env python3
"""Enable arm and MoveJ all joints to 0 (position mode). Arg: speed% (default 15).
Leaves the gripper untouched. Arm ends ENABLED & holding at zero."""
import time, sys
from piper_sdk import C_PiperInterface_V2
SPEED = int(sys.argv[1]) if len(sys.argv) > 1 else 15
TOL, TMO = 0.5, 30.0
piper = C_PiperInterface_V2("can0"); piper.ConnectPort(); time.sleep(0.4)
def joints():
    js = piper.GetArmJointMsgs().joint_state
    return [getattr(js,f"joint_{i}") for i in range(1,7)]
print("start (deg):", [round(v/1000.0,1) for v in joints()])
t0=time.time()
while not piper.EnablePiper():
    if time.time()-t0>5: print("ENABLE TIMEOUT"); sys.exit(1)
    time.sleep(0.01)
print(f"enabled; homing to zero at {SPEED}% ...")
t0=time.time()
while True:
    piper.MotionCtrl_2(0x01,0x01,SPEED,0x00); piper.JointCtrl(0,0,0,0,0,0)
    cur=joints(); err=max(abs(v) for v in cur)/1000.0
    print("  J(deg):", [round(v/1000.0,1) for v in cur], "max_err=%.2f"%err)
    if err<=TOL: print("REACHED ZERO"); break
    if time.time()-t0>TMO: print("TIMEOUT - holding"); break
    time.sleep(0.02)
print("done (arm enabled & holding at zero)")
