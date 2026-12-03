"""Read-only access to an RB-Y1 over the rby1-sdk RPC.

Only query calls are used here. Nothing in this module may call power, servo,
brake, control-manager, command, parameter-write, tool-flange-write or LED APIs;
tests/test_readonly.py enforces that by scanning the source.

Units follow include/rby1-sdk/robot_state.h: joint rad -> reported in deg, rad/s -> deg/s,
current A, torque N·m, temperature °C, tool-flange gyro rad/s, acceleration m/s².
FT sensor force N, torque N·m per rby1-sdk python docs; torque scale is disputed (see wrist_sensors).
"""

import math
import os
import re
import subprocess
import threading

import rby1_sdk as rby

GROUPS = ("all", "torso", "right_arm", "left_arm", "head", "wheels")
LOG_LEVELS = ("Trace", "Debug", "Info", "Warn", "Error", "Critical")
NO_FIRMWARE = ("-1", "Unknown", "")
MOTOR_TYPES = {0: "simulator", 1: "rbmotor", 2: "dynamixel"}  # robot_state.h
# RPC parameters such as hotspot.password must never be returned.
SECRET_PARAM = re.compile(r"pass|secret|token|key", re.I)


class RobotQueryError(Exception):
    """A failure whose message tells the agent what to do next."""


def _deg(x):
    """rad -> deg; None for uninitialised values (seen as 1e+211 on an unpowered robot)."""
    return round(math.degrees(x), 3) if math.isfinite(x) and abs(x) < 1e3 else None


def _vec(v, nd=4):
    return [round(float(a), nd) for a in v]


def _enum(e):
    return str(e).split(".")[-1]


class ReadOnlyRobot:
    def __init__(self, address):
        self.address = address
        self._robot = None
        self._lock = threading.Lock()

    # Connection --------------------------------------------------------------
    def _connect(self):
        """Connect, then reconnect with the model the robot reports (A or M)."""
        probe = rby.create_robot(self.address, "a")
        if not probe.connect():
            raise RobotQueryError(
                f"Cannot reach the robot RPC at {self.address}. Check that the robot is switched "
                "on and that this server runs on the robot UPC (the RPC network 192.168.30.x is "
                "only reachable from the UPC).")
        model = probe.get_robot_info().robot_model_name.strip().lower()
        if model not in ("a", "m"):
            raise RobotQueryError(f"Robot reports unknown model {model!r}; expected A or M.")
        if model == "a":
            return probe
        probe.disconnect()
        robot = rby.create_robot(self.address, model)
        if not robot.connect():
            raise RobotQueryError(f"Connected as model A but reconnecting as {model.upper()} "
                                  f"to {self.address} failed; retry the call.")
        return robot

    @property
    def robot(self):
        with self._lock:
            if self._robot is None or not self._robot.is_connected():
                self._robot = self._connect()
            return self._robot

    def _group_idx(self, group):
        m = self.robot.model()
        idx = {"all": list(range(m.robot_dof)), "torso": m.torso_idx,
               "right_arm": m.right_arm_idx, "left_arm": m.left_arm_idx,
               "head": m.head_idx, "wheels": m.mobility_idx}
        if group not in idx:
            raise RobotQueryError(f"Unknown group {group!r}. Use one of: {', '.join(GROUPS)}.")
        return list(idx[group])

    def _powered(self, state):
        return any(_enum(p.state) == "PowerOn" for p in state.power_states)

    # Queries -----------------------------------------------------------------
    def info(self, detailed=False):
        i = self.robot.get_robot_info()
        by_fw = {}
        for j in i.joint_infos:
            by_fw.setdefault(j.firmware_version or "Unknown", []).append(j.name)
        out = {
            "rpc_address": self.address,
            "robot_model": i.robot_model_name,
            "robot_model_version": i.robot_model_version,
            "rpc_version": i.version,
            "rpc_sdk_version": i.sdk_version,
            "dof": i.degree_of_freedom,
            "joints_by_firmware": by_fw,
        }
        missing = [j.name for j in i.joint_infos if j.firmware_version in NO_FIRMWARE]
        if missing:
            out["note"] = (f"No firmware version for {missing}. All joints report none while the "
                           "robot is unpowered; head joints report none even when powered.")
        if detailed:
            out.update({
                "robot_version": i.robot_version,
                "rpc_sdk_commit": i.sdk_commit_id,
                "client_sdk_version": getattr(rby, "__version__", "unknown"),
                "power_devices": [p.name for p in i.power_infos],
                "emo_devices": [e.name for e in i.emo_infos],
                "joints": [{"name": j.name, "product": j.product_name,
                            "firmware": j.firmware_version, "has_brake": j.has_brake}
                           for j in i.joint_infos],
            })
        return out

    def status(self, detailed=False):
        r = self.robot
        i, s, cm = r.get_robot_info(), r.get_state(), r.get_control_manager_state()
        names = r.model().robot_joint_names
        servo = [n for n, js in zip(names, s.joint_states) if _enum(js.fet_state) == "On"]
        not_ready = [n for n, ok in zip(names, s.is_ready) if not ok]
        collisions = sorted(s.collisions, key=lambda c: c.distance)
        out = {
            "power": {p.name: _enum(st.state) for p, st in zip(i.power_infos, s.power_states)},
            "servo_on": "all" if len(servo) == len(names) else servo,
            "control_manager": _enum(cm.state),
            "control_state": _enum(cm.control_state),
            "emo": {e.name: _enum(st.state) for e, st in zip(i.emo_infos, s.emo_states)},
            "battery_percent": round(s.battery_state.level_percent, 1),
            "joints_not_ready": "all" if len(not_ready) == len(names) else not_ready,
            "closest_link_pairs": [{"links": [c.link1, c.link2], "distance_m": round(c.distance, 4)}
                                   for c in collisions[: (len(collisions) if detailed else 3)]],
        }
        if not self._powered(s):
            out["note"] = ("All power devices are off: joint positions read 0, so the link "
                           "distances are for the zero pose and wrist sensor values are not live.")
        if detailed:
            out.update({
                "power_voltage_V": {p.name: round(st.voltage, 2)
                                    for p, st in zip(i.power_infos, s.power_states)},
                "motor_power_on": [n for n, js in zip(names, s.joint_states) if js.power_on],
                "control_time_scale": cm.time_scale,
                "control_enabled_joints": [names[k] for k in cm.enabled_joint_idx],
                "control_unlimited_mode": cm.unlimited_mode_enabled,
                "battery": {"voltage_V": round(s.battery_state.voltage, 2),
                            "current_A": round(s.battery_state.current, 2)},
                "rpc_system": str(s.system_stat),
                "state_timestamp": str(s.timestamp),
            })
        return out

    def joints(self, group="all", detailed=False):
        r = self.robot
        s = r.get_state()
        names = r.model().robot_joint_names
        rows = []
        for k in self._group_idx(group):
            js = s.joint_states[k]
            controlled = _enum(js.run_state) == "ControlOn"
            row = {
                "name": names[k],
                "position_deg": _deg(js.position),
                "current_A": round(js.current, 3),
                "temperature_C": js.temperature,
                "servo_on": _enum(js.fet_state) == "On",
            }
            if detailed:
                row.update({
                    "motor_type": MOTOR_TYPES.get(js.motor_type, js.motor_type),
                    # Target is only meaningful while a controller drives the joint.
                    "target_position_deg": _deg(js.target_position) if controlled else None,
                    "velocity_deg_s": _deg(js.velocity),
                    "torque_Nm": round(js.torque, 3),
                    "motor_power_on": js.power_on,
                    "ready": js.is_ready,
                    "run_state": _enum(js.run_state),
                    "fet_state": _enum(js.fet_state),
                    "init_state": _enum(js.init_state),
                })
            rows.append(row)
        out = {"group": group, "joints": rows}
        if not self._powered(s):
            out["note"] = "Robot is unpowered: positions read 0 and are not real."
        return out

    def wrist_sensors(self, detailed=False):
        s = self.robot.get_state()
        out = {}
        for side, tf, ft in (("right", s.tool_flange_right, s.ft_sensor_right),
                             ("left", s.tool_flange_left, s.ft_sensor_left)):
            row = {
                "gyro_rad_s": _vec(tf.gyro),
                "acceleration_m_s2": _vec(tf.acceleration),
                "ft_force_N": _vec(ft.force, 3),
                "ft_torque_Nm": _vec(ft.torque, 4),
            }
            if detailed:
                row.update({
                    "tool_flange_output_V": tf.output_voltage,
                    "switch_A": tf.switch_A,
                    "digital_in_A_B": [tf.digital_input_A, tf.digital_input_B],
                    "digital_out_A_B": [tf.digital_output_A, tf.digital_output_B],
                    "tool_flange_age_s": tf.time_since_last_update.total_seconds(),
                    "ft_age_s": ft.time_since_last_update.total_seconds(),
                })
            out[side] = row
        out["ft_note"] = ("FT units N and N·m per rby1-sdk (python/robot_state.cpp). Torque scale is disputed: the RPC decodes raw/2000 (rby1 core/hardware/driver/ft_sensor.cpp, unchanged since 2024-08) but the AIDIN sensor manual says raw/1000, so torque may be half the true value.")
        if not self._powered(s):
            out["note"] = "Robot is unpowered: these values are not live."
        return out

    def logs(self, min_level="Warn", contains="", scan=500, limit=30):
        if min_level not in LOG_LEVELS:
            raise RobotQueryError(f"Unknown min_level {min_level!r}. Use one of: {', '.join(LOG_LEVELS)}.")
        scan = max(1, min(int(scan), 5000))
        floor = LOG_LEVELS.index(min_level)
        hits = []
        for lg in self.robot.get_last_log(scan):
            lvl = _enum(lg.level)
            if LOG_LEVELS.index(lvl) >= floor and (not contains or contains in lg.message):
                hits.append({"time": str(lg.robot_system_timestamp), "level": lvl, "message": lg.message})
        out = {"scanned_lines": scan, "matches": len(hits), "logs": hits[-int(limit):]}
        if len(hits) > limit:
            out["truncated"] = (f"Showing the newest {limit} of {len(hits)} matches. Narrow with "
                                "`contains` or a higher `min_level`, or raise `limit`.")
        if not hits:
            out["hint"] = (f"No {min_level}+ lines in the last {scan} log lines. Raise `scan` (max "
                           "5000) to look further back, or use rby1_list_fault_logs for past faults.")
        return out

    def fault_logs(self, limit=20, offset=0):
        files = sorted(self.robot.get_fault_log_list(), reverse=True)
        page = files[int(offset): int(offset) + int(limit)]
        nxt = int(offset) + len(page)
        return {"total": len(files), "offset": int(offset), "files": page,
                "has_more": nxt < len(files), "next_offset": nxt if nxt < len(files) else None}

    def parameters(self, name_contains=""):
        r = self.robot
        out = {name: "<redacted>" if SECRET_PARAM.search(name) else r.get_parameter(name)
               for name, _ in r.get_parameter_list() if name_contains in name}
        if not out:
            raise RobotQueryError(f"No parameter name contains {name_contains!r}. Call with an "
                                  "empty filter to list all names.")
        return out

    def health(self):
        """One-call check: power, servo, control manager, EMO, battery, joints, logs, faults."""
        st = self.status()
        js = self.joints("all")["joints"]
        logs = self.logs("Warn", scan=500, limit=5)
        faults = self.fault_logs(limit=1)
        findings = []
        if all(v != "PowerOn" for v in st["power"].values()):
            findings.append("All power devices are off.")
        if any(v != "Released" for v in st["emo"].values()):
            findings.append(f"EMO not released: {st['emo']}.")
        if st["control_manager"] in ("MinorFault", "MajorFault"):
            findings.append(f"Control manager is in {st['control_manager']}.")
        if st["servo_on"] and st["joints_not_ready"]:
            findings.append(f"Servo is on but joints not ready: {st['joints_not_ready']}.")
        if logs["matches"]:
            findings.append(f"{logs['matches']} Warn+ log lines in the last 500 lines.")
        hottest = sorted(js, key=lambda j: j["temperature_C"], reverse=True)[:3]
        return {
            "findings": findings or ["No power, EMO, control-manager or log problems found."],
            "power": st["power"],
            "servo_on": st["servo_on"],
            "control_manager": st["control_manager"],
            "emo": st["emo"],
            "battery_percent": st["battery_percent"],
            "hottest_joints_C": {j["name"]: j["temperature_C"] for j in hottest},
            "recent_warnings": logs["logs"],
            "latest_fault_log": faults["files"][0] if faults["files"] else None,
            "fault_log_total": faults["total"],
        }


# Dynamixel gripper (runs only on the UPC that owns the gripper USB port) ------------
# XM430 control table: (name, address, length, scale, unit).
# https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/
DXL_FIELDS = (
    ("model_number", 0, 2, 1, ""),
    ("firmware_version", 6, 1, 1, ""),
    ("operating_mode", 11, 1, 1, ""),
    ("temperature_limit", 31, 1, 1, "C"),
    ("max_voltage", 32, 2, 0.1, "V"),
    ("min_voltage", 34, 2, 0.1, "V"),
    ("current_limit", 38, 2, 2.69e-3, "A"),
    ("shutdown", 63, 1, 1, ""),
    ("torque_enable", 64, 1, 1, ""),
    ("hardware_error_status", 70, 1, 1, ""),
    ("goal_current", 102, 2, 2.69e-3, "A"),
    ("present_current", 126, 2, 2.69e-3, "A"),
    ("present_position", 132, 4, 1, "tick"),
    ("present_input_voltage", 144, 2, 0.1, "V"),
    ("present_temperature", 146, 1, 1, "C"),
)
# Shutdown(63) / Hardware Error Status(70) bits; factory Shutdown default = 52.
DXL_ERROR_BITS = {0: "input_voltage", 2: "overheating", 3: "motor_encoder",
                  4: "electrical_shock", 5: "overload"}


def _signed(v, nbytes):
    bits = 8 * nbytes
    return v - (1 << bits) if v >= 1 << (bits - 1) else v


def _bits(v):
    return [name for b, name in DXL_ERROR_BITS.items() if v >> b & 1]


def read_gripper_dynamixel(robot, port="/dev/rby1_gripper", baud=2_000_000, ids=(0, 1)):
    """Read the gripper XM430 control table without changing anything."""
    s = robot.robot.get_state()
    volts = {"right": s.tool_flange_right.output_voltage, "left": s.tool_flange_left.output_voltage}
    if not all(0 < v < 50 for v in volts.values()):
        raise RobotQueryError(
            f"Tool flange output is {volts} V, so the gripper motors are unpowered. This read-only "
            "server will not switch it on. Ask the user to switch the tool flange to 12 V (a power "
            "command that needs their approval), then call again.")
    if not os.path.exists(port):
        raise RobotQueryError(f"{port} does not exist here. This tool works only when the server "
                              "runs on the robot UPC that owns the gripper USB port.")
    dev = os.path.realpath(port)
    busy = subprocess.run(["fuser", dev], capture_output=True, text=True).stdout.strip()
    if busy:
        raise RobotQueryError(f"{dev} is in use by pid {busy} (e.g. lerobot). Reading now could "
                              "disturb it; ask the user to stop that program first.")
    bus = rby.DynamixelBus(port)
    if not (bus.open_port() and bus.set_baud_rate(baud)):
        raise RobotQueryError(f"Cannot open {port}; check its permissions (udev rule).")
    alive = [i for i in ids if bus.ping(i)]
    if not alive:
        raise RobotQueryError(f"No Dynamixel answered on ids {list(ids)} at {baud} baud.")
    motors = {i: {} for i in alive}
    for name, addr, length, scale, unit in DXL_FIELDS:
        for mid, raw in bus.group_fast_sync_read(alive, addr, length) or []:
            raw = _signed(raw, length) if name in ("present_current", "goal_current") else raw
            val = raw if scale == 1 else round(raw * scale, 3)
            motors[mid][name] = f"{val} {unit}".strip() if unit else val
    for m in motors.values():
        for key in ("shutdown", "hardware_error_status"):
            if key in m:
                m[key] = {"raw": m[key], "bits": _bits(m[key])}
    del bus  # the binding has no close_port(); dropping it releases the port
    return {"port": dev, "tool_flange_V": volts, "motors": motors,
            "note": "shutdown.bits = faults that switch torque off; factory default raw = 52 "
                    "(overheating, electrical_shock, overload)."}
