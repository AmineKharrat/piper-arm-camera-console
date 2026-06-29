#!/usr/bin/env bash
# (Re)force the Percipio GM461 to its static IP. Run after each camera power-on.
~/camport4/sample/build/bin/ForceDeviceIP -force <YOUR-CAMERA-MAC> 192.168.7.10 255.255.255.0 192.168.7.1
sleep 2; ping -c2 -W1 192.168.7.10
