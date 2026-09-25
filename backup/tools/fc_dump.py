"""Read every parameter and the on-board log list from an ArduPilot FC over MAVLink."""
import os, struct, sys, time
from pymavlink import mavutil

port, out = sys.argv[1], sys.argv[2]
os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
m = mavutil.mavlink_connection(port, baud=115200)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("no heartbeat")
print(f"heartbeat sys={m.target_system} comp={m.target_component}")

m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)
ver = m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=5)
if ver:
    print("flight sw", hex(ver.flight_sw_version), "git", bytes(ver.flight_custom_version).hex(), "uid", ver.uid)

def f32(v):
    # shortest text that round-trips to the same float32 the FC stores
    exact = struct.pack("<f", v)
    for digits in range(6, 10):
        text = f"{v:.{digits}g}"
        if struct.pack("<f", float(text)) == exact:
            return text
    return repr(v)

params, total = {}, None
m.mav.param_request_list_send(m.target_system, m.target_component)
deadline = time.time() + 60
while time.time() < deadline:
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    if msg is None:
        # re-request anything missing rather than trusting one pass over USB
        missing = [i for i in range(total or 0) if i not in params]
        if not missing:
            break
        for i in missing[:50]:
            m.mav.param_request_read_send(m.target_system, m.target_component, b"", i)
        continue
    total = msg.param_count
    params[msg.param_index] = (msg.param_id, msg.param_value, msg.param_type, msg.get_srcComponent())
    if len(params) == total:
        break

print(f"params {len(params)}/{total}")
rows = sorted(params.values())
REAL32 = mavutil.mavlink.MAV_PARAM_TYPE_REAL32

# QGroundControl's format, as written by its ParameterManager
with open(out + "s", "w") as f:
    f.write("# Onboard parameters for Vehicle 1\n#\n# Stack: ArduPilot\n# Vehicle: Multi-Rotor\n"
            "# Version: 4.7.1 \n# Git Revision: dbe79216\n#\n# Vehicle-Id Component-Id Name Value Type\n")
    for name, value, ptype, comp in rows:
        text = f"{value:.18f}" if ptype == REAL32 else str(int(value))
        f.write(f"{m.target_system}\t{comp}\t{name}\t{text}\t{ptype}\n")

# Mission Planner / Methodic Configurator format
with open(out, "w") as f:
    for name, value, ptype, _ in rows:
        f.write(f"{name},{f32(value) if ptype == REAL32 else int(value)}\n")

m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
while (e := m.recv_match(type="LOG_ENTRY", blocking=True, timeout=3)) is not None:
    print(f"log id={e.id} size={e.size} time_utc={e.time_utc}")
    if e.id == e.last_log_num:
        break
