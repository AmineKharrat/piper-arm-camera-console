#!/usr/bin/env python3
"""Read-only: print joint angles (deg), firmware, gripper. No motion."""
import time
from piper_sdk import C_PiperInterface_V2
piper = C_PiperInterface_V2("can0"); piper.ConnectPort(); time.sleep(0.4)
def joints():
    js = piper.GetArmJointMsgs().joint_state
    return [round(getattr(js,f"joint_{i}")/1000.0,2) for i in range(1,7)]
print("J1..J6 (deg):", joints())
try: print("Firmware:", piper.GetPiperFirmwareVersion())
except Exception as e: print("fw:", e)
try: print("Gripper:", piper.GetArmGripperMsgs().gripper_state.grippers_angle)
except Exception as e: print("gripper:", e)
