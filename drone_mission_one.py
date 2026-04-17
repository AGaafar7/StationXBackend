"""
Custom Drone GCS App
"""

from pymavlink import mavutil
import time
import sys
import threading
import select

PORT = "/dev/tty.usbserial-0001"
BAUD = 57600
MIN_VOLTAGE = 14.5

def indoor_mission():
    print(">>> Starting indoor mission")

    # 1. Set GUIDED mode
    master.set_mode_apm("GUIDED")
    time.sleep(2)

    # 2. Arm
    print(">>> Arming")
    master.arducopter_arm()
    master.motors_armed_wait()
    print(">>> Armed")

    # Helper function to send altitude target
    def send_altitude(z, duration=3):
        print(f">>> Moving to {abs(z)} meters")
        start = time.time()
        while time.time() - start < duration:
            master.mav.set_position_target_local_ned_send(
                0,
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111000111,
                0, 0, z,   # Z target
                0, 0, 0,
                0, 0, 0,
                0, 0
            )
            time.sleep(0.2)

    # 3. Takeoff to 3m
    send_altitude(-3, duration=5)

    # 4. Hold at 3m
    print(">>> Holding at 3m")
    time.sleep(10)

    # 5. Descend to 1.5m
    send_altitude(-1.5, duration=4)

    # 6. Hold at 1.5m
    print(">>> Holding at 1.5m")
    time.sleep(5)

    # 7. Land
    print(">>> Landing")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,
        0, 0, 0, 0, 0, 0, 0
    )

    print(">>> Mission complete")

def get_altitude():
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    return msg.relative_alt / 1000.0  # convert mm → meters

def go_to_altitude(target_alt):
    print(f">>> Target: {target_alt} m")

    while True:
        alt = get_altitude()
        print(f"Current Alt: {alt:.2f}")

        # send command continuously
        master.mav.set_position_target_local_ned_send(
            0,
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111000111,
            0, 0, -target_alt,
            0, 0, 0,
            0, 0, 0,
            0, 0
        )

        # stop condition (tolerance)
        if abs(alt - target_alt) < 0.2:
            print(">>> Target reached")
            break

        time.sleep(0.2)

def indoor_mission_feedback():
    print(">>> Starting feedback mission")

    master.set_mode_apm("GUIDED")
    time.sleep(2)

    master.arducopter_arm()
    master.motors_armed_wait()

    # Go to 3m
    go_to_altitude(3)

    time.sleep(2)

    # Go to 1.5m
    go_to_altitude(1.5)

    time.sleep(1)

    # Land
    print(">>> Landing")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,
        0,0,0,0,0,0,0
    )

def keyboard_listener():
    global master

    print("\nKeyboard control ready:")
    print("  [a] ARM")
    print("  [d] DISARM\n")

    while True:
        if select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)

            if key == "a":
                print(">>> ARM command sent")
                master.arducopter_arm()

            elif key == "d":
                print(">>> DISARM command sent")
                master.arducopter_disarm()
            elif key == "1":
                print("Mission one execution")
                threading.Thread(target=indoor_mission_feedback, daemon=True).start()


print("Connecting...")
master = mavutil.mavlink_connection(PORT, baud=BAUD)
master.wait_heartbeat()
print("Connected\n")
threading.Thread(target=keyboard_listener, daemon=True).start()

state = {
    "armed": False,
    "mode": "UNKNOWN",
    "voltage": None,
    "gps_fix": 0,
    "satellites": 0,
    "rc_ok": False,
    "ekf_ok": False,
    "prearm_errors": []
}

armed_command_sent = False
arm_attempt_time = None

master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    4,
    1
)

print("Running full health validation...\n")

last_report = time.time()

while True:
    msg = master.recv_match(blocking=True)
    if not msg:
        continue

    mtype = msg.get_type()

    if mtype == "HEARTBEAT":
        state["armed"] = bool(
            msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

        state["mode"] = mavutil.mode_string_v10(msg) or "UNKNOWN"

    elif mtype == "SYS_STATUS":
        state["voltage"] = msg.voltage_battery / 1000.0

    elif mtype == "GPS_RAW_INT":
        state["gps_fix"] = msg.fix_type
        state["satellites"] = msg.satellites_visible

    elif mtype == "RC_CHANNELS":
        state["rc_ok"] = all([
            900 < msg.chan1_raw < 2100,
            900 < msg.chan2_raw < 2100,
            900 < msg.chan3_raw < 2100,
            900 < msg.chan4_raw < 2100
        ])

    elif mtype == "EKF_STATUS_REPORT":
        state["ekf_ok"] = (mtype == "EKF_STATUS_REPORT" and msg.flags < 128)

    elif mtype == "STATUSTEXT":
        text = msg.text
        if "PreArm" in text:
            if text not in state["prearm_errors"]:
                state["prearm_errors"].append(text)

    if time.time() - last_report > 2:
        last_report = time.time()

        print("\n========== HEALTH REPORT ==========")
        print("Link: OK")
        print(f"Mode: {state['mode']}")
        print(f"Armed: {'YES' if state['armed'] else 'NO'}")
        if state["voltage"] is not None:
            print(f"Battery: {state['voltage']:.2f}V")
            if state["voltage"] < MIN_VOLTAGE:
                print("Battery LOW")
        print(f"GPS Fix: {state['gps_fix']} | Sats: {state['satellites']}")
        if state["gps_fix"] < 3:
            print("No 3D Fix")
        print(f"RC: {'OK' if state['rc_ok'] else 'NOT DETECTED'}")
        print(f"EKF: {'OK' if state['ekf_ok'] else 'NOT READY'}")
        if state["prearm_errors"]:
            print("\nPre-arm Errors:")
            for err in state["prearm_errors"]:
                print(f" - {err}")
        else:
            print("\nNo Pre-arm Errors")

        can_arm = (
            (state["voltage"] is not None and state["voltage"] > MIN_VOLTAGE) and
            state["gps_fix"] >= 3 and
            state["rc_ok"] and
            state["ekf_ok"] and
            len(state["prearm_errors"]) == 0
        )

        print("\n==============================")
        print("ARMABLE:", "YES" if can_arm else "NO")
        print("================================\n")

        if can_arm and not armed_command_sent:
            print("Attempting to ARM...")
            #master.arducopter_arm()
            armed_command_sent = True
            arm_attempt_time = time.time()
        if armed_command_sent and not state["armed"]:
            if time.time() - arm_attempt_time > 5:
                print("Arming failed (timeout)")
        if state["armed"]:
            print("Drone is ARMED")
        state["prearm_errors"] = []