"""
Stable Indoor GUIDED_NOGPS Altitude Controller (Production-Grade)
ArduPilot / Cube Orange
"""

from pymavlink import mavutil
import time
import threading
import select
import sys
from fastapi import WebSocket, FastAPI
import json
import asyncio

# =========================================================
# CONFIG
# =========================================================
PORT = "/dev/tty.usbserial-0001"
BAUD = 57600
app = FastAPI()
clients = []

CONTROL_RATE = 20
DT = 1.0 / CONTROL_RATE

DEADBAND = 0.05
MAX_UP_VEL = 0.8
MAX_DOWN_VEL = 0.4

# =========================================================
# STATE
# =========================================================
state = {
    "armed": False,
    "mode": "UNKNOWN",
    "altitude": 0.0,
    "ekf_ok": False,
}

lock = threading.Lock()

# =========================================================
# FILTER
# =========================================================
class LowPassFilter:
    def __init__(self, alpha=0.25):
        self.alpha = alpha
        self.value = 0.0

    def update(self, x):
        self.value = self.alpha * x + (1 - self.alpha) * self.value
        return self.value

alt_filter = LowPassFilter()

# =========================================================
# PID
# =========================================================
class PID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.i = 0
        self.prev = 0

    def update(self, e):
        self.i += e * DT
        self.i = max(min(self.i, 2.0), -2.0)

        d = (e - self.prev) / DT
        self.prev = e

        return self.kp * e + self.ki * self.i + self.kd * d

pid = PID(0.9, 0.15, 0.25)

# =========================================================
# MAVLINK
# =========================================================
def send_vz(vz):
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000111111000111,
        0, 0, 0,
        0, 0, vz,
        0, 0, 0,
        0, 0
    )

# =========================================================
# ALTITUDE UPDATE
# =========================================================
def update_altitude(msg):
    alt = -msg.z
    with lock:
        state["altitude"] = alt_filter.update(alt)

# =========================================================
# EKF CHECK
# =========================================================
def check_ekf():
    print(">>> Checking EKF...")
    for _ in range(50):
        msg = master.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1)
        if msg and (msg.flags & mavutil.mavlink.EKF_ATTITUDE):
            state["ekf_ok"] = True
            return True
    return False

# =========================================================
# CONTROL LOOP
# =========================================================
target_alt = 0
control_active = False

def control_loop():
    global target_alt, control_active

    while True:
        start = time.time()

        if not control_active:
            time.sleep(0.05)
            continue

        with lock:
            current = state["altitude"]

        error = target_alt - current

        if abs(error) < DEADBAND:
            vz = 0
        else:
            vz = pid.update(error)

        vz = max(min(vz, MAX_UP_VEL), -MAX_DOWN_VEL)

        send_vz(-vz)

        print(f"[CTRL] Alt={current:.2f} Target={target_alt:.2f} Vz={vz:.2f}")

        # Soft failsafe
        if current > 4.5:
            print("WARNING: altitude too high → correcting")
            target_alt = 2.0

        # Landing detection
        if target_alt == 0 and current < 0.15:
            print(">>> LANDED → DISARM")
            control_active = False
            master.arducopter_disarm()

        elapsed = time.time() - start
        time.sleep(max(0, DT - elapsed))

# =========================================================
# HELPERS
# =========================================================
def wait_until_reached(target):
    stable = 0
    start = time.time()

    while True:
        with lock:
            alt = state["altitude"]

        if abs(alt - target) < 0.15:
            stable += 1
        else:
            stable = 0

        if stable > 20:
            print(">>> TARGET STABLE")
            return

        if time.time() - start > 20:
            print(">>> TIMEOUT")
            return

        time.sleep(0.05)

def smooth_altitude_change(target, step=0.05, delay=0.1):
    global target_alt

    while True:
        with lock:
            current = state["altitude"]

        if abs(current - target) < 0.05:
            break

        if current < target:
            target_alt = current + step
        else:
            target_alt = current - step

        time.sleep(delay)

# =========================================================
# MISSION
# =========================================================
def mission():
    global control_active, target_alt

    print(">>> GUIDED_NOGPS MODE")
    master.set_mode_apm("GUIDED_NOGPS")
    time.sleep(2)

    if state["mode"] != "GUIDED_NOGPS":
        print("MODE SWITCH FAILED")
        return

    print(">>> ARMING")
    master.arducopter_arm()

    for _ in range(30):
        if state["armed"]:
            break
        time.sleep(0.1)

    if not state["armed"]:
        print("ARM FAILED")
        return

    if not check_ekf():
        print("EKF FAIL")
        return

    # TAKEOFF
    print(">>> TAKEOFF → 3m")
    pid.i = 0
    pid.prev = 0

    target_alt = 3.0
    control_active = True
    wait_until_reached(3.0)

    print(">>> HOLD")
    time.sleep(3)

    # DESCEND
    print(">>> DESCEND → 1.5m")
    smooth_altitude_change(1.5)

    print(">>> HOLD")
    time.sleep(3)

    # LAND
    print(">>> LAND")
    smooth_altitude_change(0.0)

# =========================================================
# KEYBOARD
# =========================================================
def keyboard():
    print("\n[1] start mission")
    print("[a] arm")
    print("[d] disarm\n")

    while True:
        if select.select([sys.stdin], [], [], 0)[0]:
            k = sys.stdin.read(1)

            if k == "1":
                threading.Thread(target=mission).start()
            elif k == "a":
                master.arducopter_arm()
            elif k == "d":
                master.arducopter_disarm()

# =========================================================
# CONNECTION
# =========================================================
print("Connecting...")
master = mavutil.mavlink_connection(PORT, baud=BAUD)
master.wait_heartbeat()
print("Connected")

# Fake GPS origin (needed sometimes)
master.mav.set_gps_global_origin_send(
    master.target_system,
    0, 0, 0,
    int(time.time() * 1e6)
)

# Start threads AFTER everything is defined
def start_background_threads():
    threading.Thread(target=control_loop, daemon=True).start()
    threading.Thread(target=keyboard, daemon=True).start()
    threading.Thread(target=mavlink_listener, daemon=True).start()

#========================================================
# Swift UI Websocket
#=========================================================
from fastapi import WebSocket

clients = []

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    clients.append(ws)

    try:
        while True:
            data = await ws.receive_text()

            # map commands to your keyboard logic
            if data == "1":
                threading.Thread(target=mission).start()
            elif data == "a":
                master.arducopter_arm()
            elif data == "d":
                master.arducopter_disarm()

    except:
        clients.remove(ws)

# =========================================================
# TELEMETRY LOOP
# =========================================================
def mavlink_listener():
    while True:
        msg = master.recv_match(blocking=True)
        if not msg:
            continue

        t = msg.get_type()

        if t == "HEARTBEAT":
            with lock:
                state["armed"] = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                state["mode"] = mavutil.mode_string_v10(msg)

        elif t == "LOCAL_POSITION_NED":
            update_altitude(msg)

        # Debug print (optional)
        with lock:
            print(f"MODE={state['mode']} ALT={state['altitude']:.2f} ARM={state['armed']}")

# Websocket broadcasting
async def broadcast():
    while True:
        with lock:
            payload = json.dumps({
                "armed": state["armed"],
                "mode": state["mode"],
                "altitude": state["altitude"]
            })

        dead_clients = []

        for c in clients:
            try:
                await c.send_text(payload)
            except:
                dead_clients.append(c)

        # Cleanup dead connections
        for dc in dead_clients:
            clients.remove(dc)

        await asyncio.sleep(0.1)


@app.on_event("startup")
async def startup_event():
    print(">>> Starting system...")

    start_background_threads()
    asyncio.create_task(broadcast())