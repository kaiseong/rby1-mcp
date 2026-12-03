"""MCP server exposing read-only RB-Y1 queries (phase 1: no motion, power or writes).

Tool design follows Anthropic's mcp-builder guide and "Writing effective tools for agents":
service-prefixed verb-first names, use-when guidance in descriptions, concise/detailed
responses, actionable errors returned as isError results.
"""

import argparse
import functools
import json
from typing import Literal

from mcp.server.fastmcp import FastMCP
from mcp.server.fastmcp.exceptions import ToolError
from mcp.types import ToolAnnotations

from .robot import ReadOnlyRobot, RobotQueryError, read_gripper_dynamixel

ResponseFormat = Literal["concise", "detailed"]
Group = Literal["all", "torso", "right_arm", "left_arm", "head", "wheels"]
Level = Literal["Trace", "Debug", "Info", "Warn", "Error", "Critical"]

mcp = FastMCP(
    "rby1_mcp",
    log_level="WARNING",
    instructions=(
        "Read-only access to one Rainbow Robotics RB-Y1 robot. No tool here moves the robot or "
        "changes power, servo, brakes, parameters or tool-flange output; if a task needs that, "
        "tell the user. Start with rby1_check_health for 'is the robot OK' questions and "
        "rby1_get_robot_info for model/version questions. Angles are in degrees."
    ),
)
_robot: ReadOnlyRobot | None = None


def _tool(title):
    """Register a read-only tool: JSON text result; RobotQueryError -> isError result."""
    def wrap(fn):
        @functools.wraps(fn)
        def inner(*a, **kw):
            try:
                return json.dumps(fn(*a, **kw), ensure_ascii=False, indent=1, default=str)
            except RobotQueryError as e:
                raise ToolError(str(e)) from None
        inner.__annotations__ = {**fn.__annotations__, "return": str}
        ann = ToolAnnotations(title=title, readOnlyHint=True, destructiveHint=False,
                              idempotentHint=True, openWorldHint=False)
        return mcp.tool(annotations=ann)(inner)
    return wrap


@_tool("Check robot health")
def rby1_check_health() -> dict:
    """One-call health check: power devices, servo, control-manager state (faults), EMO,
    battery, the three hottest joints, Warn+ lines in the last 500 log lines and the newest
    fault-log file.

    Use when: asked whether the robot is OK, why it will not move, or before any diagnosis.
    Don't use when: you need full per-joint values (use rby1_get_joint_states).
    Returns: {findings: [str], power, servo_on, control_manager, emo, battery_percent,
    hottest_joints_C, recent_warnings, latest_fault_log, fault_log_total}.
    """
    return _robot.health()


@_tool("Get robot model and firmware")
def rby1_get_robot_info(response_format: ResponseFormat = "concise") -> dict:
    """Robot model (A or M), model version (e.g. v1.2), RPC/SDK versions and joint firmware
    versions grouped by version.

    Use when: asked which robot, version or firmware this is.
    response_format='detailed' adds per-joint product/firmware/brake, power and EMO device names.
    """
    return _robot.info(response_format == "detailed")


@_tool("Get power, servo and control state")
def rby1_get_status(response_format: ResponseFormat = "concise") -> dict:
    """Power state per device (5v/12v/24v/48v), which joints have servo on, control-manager
    state (Idle / Enabled / MinorFault / MajorFault) and control state (Idle / Executing /
    Switching, i.e. whether some program is commanding the robot), EMO, battery %, joints not
    ready, and the closest link pairs from the self-collision check (distance in metres).

    Use when: checking whether someone else is controlling the robot or why it is not ready.
    response_format='detailed' adds voltages, motor-power flags, control details, RPC load.
    """
    return _robot.status(response_format == "detailed")


@_tool("Get joint states")
def rby1_get_joint_states(group: Group = "all", response_format: ResponseFormat = "concise") -> dict:
    """Per-joint position (deg), current (A), temperature (°C) and servo-on flag.

    Use when: asked for the current pose, a joint's temperature/current, or which joint is off.
    group limits the joints (e.g. 'right_arm' = right_arm_0..6).
    response_format='detailed' adds motor type, target position (only while controlled),
    velocity (deg/s), torque (N·m), ready flag and run/FET/init states.
    """
    return _robot.joints(group, response_format == "detailed")


@_tool("Get wrist IMU and FT sensors")
def rby1_get_wrist_sensors(response_format: ResponseFormat = "concise") -> dict:
    """Right and left wrist: tool-flange IMU gyro (rad/s) and acceleration (m/s², ~9.8 at rest)
    and force (N) / torque (N·m) sensor values. The torque scale is disputed (RPC raw/2000 vs
    sensor manual raw/1000); mention this when torque magnitudes matter. RB-Y1 v1.3 has no
    wrist FT sensor.

    Use when: asked about wrist IMU, gravity direction at the wrist, or FT readings.
    response_format='detailed' adds tool-flange output voltage, digital I/O and data age.
    """
    return _robot.wrist_sensors(response_format == "detailed")


@_tool("Search robot logs")
def rby1_search_logs(min_level: Level = "Warn", contains: str = "", scan: int = 500,
                     limit: int = 30) -> dict:
    """Search the newest `scan` RPC log lines (max 5000) for lines at or above min_level that
    contain `contains`; returns the newest `limit` matches.

    Use when: looking for recent errors/warnings or a specific message. Most lines are Debug
    RPC chatter, so keep min_level at Warn unless you need more.
    Don't use when: you need faults from previous days (use rby1_list_fault_logs).
    """
    return _robot.logs(min_level, contains, scan, limit)


@_tool("List fault logs")
def rby1_list_fault_logs(limit: int = 20, offset: int = 0) -> dict:
    """Fault-log files stored on the RPC, newest first; the file name is the fault time
    (logs/fault-YYYY-MM-DD_HH-MM-SS-ms.csv). Paginate with offset / next_offset.

    Use when: asked when the robot last faulted or how often it faulted.
    """
    return _robot.fault_logs(limit, offset)


@_tool("Get RPC parameters")
def rby1_get_parameters(name_contains: str = "") -> dict:
    """RPC parameters and their current values (read only), filtered by name substring,
    e.g. 'canceling_time' or 'cutoff_frequency'. Empty filter lists all (~40).
    """
    return _robot.parameters(name_contains)


@_tool("Read gripper Dynamixel registers")
def rby1_read_gripper_motors() -> dict:
    """Gripper XM430 registers for both motors: model, firmware, operating mode, temperature
    limit, voltage limits, current limit (A), shutdown and hardware-error bits (decoded),
    torque enable, present current/position/voltage/temperature.

    Use when: asked about gripper current limit, grip-force setting, overload/overheat
    protection or a gripper fault.
    Requirements (otherwise it returns an error saying what to do): server runs on the robot
    UPC, tool flange already at 12 V, and no other program (e.g. lerobot) holds the port.
    """
    return read_gripper_dynamixel(_robot)


def main():
    global _robot
    ap = argparse.ArgumentParser(description="Read-only RB-Y1 MCP server (stdio)")
    ap.add_argument("--address", default="192.168.30.1:50051", help="robot RPC host:port")
    args = ap.parse_args()
    _robot = ReadOnlyRobot(args.address)
    mcp.run()
