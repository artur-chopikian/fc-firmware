"""Recursively list the FC's file system over MAVLink FTP."""
import logging, sys
from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP

logging.basicConfig(level=logging.WARNING)
m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
# wait for the autopilot itself, not a component id 0 heartbeat
while True:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=10)
    if hb is None:
        sys.exit("no heartbeat")
    if hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
        break
sysid, comp = hb.get_srcSystem(), hb.get_srcComponent()
print(f"autopilot sys={sysid} comp={comp}")
ftp = MAVFTP(m, sysid, comp)


def walk(path):
    ret = ftp.cmd_list([path])
    if ret.error_code:
        print(f"{path}: error {ret.error_code}")
        return
    for e in ret.directory_listing or []:
        if e.name in (".", ".."):
            continue
        full = path.rstrip("/") + "/" + e.name
        print(f"{'DIR ' if e.is_dir else 'FILE'} {e.size_b:>10} {full}")
        if e.is_dir:
            walk(full)


for root in sys.argv[2:] or ["/"]:
    walk(root)
