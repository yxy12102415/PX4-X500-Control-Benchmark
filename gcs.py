"""Minimal simulation ground station. Runs only in a loopback-only container."""
import os,time
from pymavlink import mavutil
assert set(os.listdir('/sys/class/net'))=={'lo'}
conn=mavutil.mavlink_connection('udpout:127.0.0.1:18570',source_system=254)
while True:
    conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0)
    time.sleep(.5)
