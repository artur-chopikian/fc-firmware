"""Download files from the FC over MAVLink FTP: sd_get.py PORT OUTDIR REMOTE..."""
import logging, os, sys
from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP

logging.basicConfig(level=logging.WARNING)
port, outdir, remotes = sys.argv[1], sys.argv[2], sys.argv[3:]
m = mavutil.mavlink_connection(port, baud=115200)
while True:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=10)
    if hb is None:
        sys.exit("no heartbeat")
    if hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
        break
ftp = MAVFTP(m, hb.get_srcSystem(), hb.get_srcComponent())

failed = []
for remote in remotes:
    local = os.path.join(outdir, remote.lstrip("/"))
    os.makedirs(os.path.dirname(local), exist_ok=True)
    ftp.cmd_ftp(["get", remote, local])
    ret = ftp.process_ftp_reply("get", timeout=600)
    size = os.path.getsize(local) if os.path.exists(local) else -1
    print(f"{'ok ' if not ret.error_code else 'ERR'} {size:>10} {remote}", flush=True)
    if ret.error_code:
        failed.append(remote)
sys.exit(1 if failed else 0)
