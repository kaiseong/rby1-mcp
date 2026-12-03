"""Phase-1 guarantees.

1. No source file calls an SDK method that changes the robot.
2. Against a reachable RPC (default: local rby1-sim), every tool answers over stdio
   and the robot's power/servo/control-manager state is the same before and after.

Run: .venv/bin/python -m pytest -q tests  (RBY1_ADDRESS=host:port to target a robot)
"""

import asyncio
import json
import os
import pathlib
import re
import sys

import pytest

SRC = pathlib.Path(__file__).resolve().parents[1] / "rby1_mcp"
ADDRESS = os.environ.get("RBY1_ADDRESS", "127.0.0.1:50051")
FORBIDDEN = (
    "power_on", "power_off", "servo_on", "servo_off", "brake_engage", "brake_release",
    "enable_control_manager", "disable_control_manager", "reset_fault_control_manager",
    "cancel_control", "send_command", "create_command_stream", "set_", "reset_", "factory_",
    "home_offset", "import_robot_model", "connect_wifi", "disconnect_wifi", "sync_time",
    "start_time_sync", "write", "reboot", "download_file",
)


def test_no_mutating_calls():
    allowed = {"set_baud_rate"}  # local serial-port setting, not sent to the motor
    for f in SRC.glob("*.py"):
        for name in re.findall(r"\.([A-Za-z_]\w*)\(", f.read_text()):
            if name in allowed:
                continue
            assert not any(name.startswith(p) or name == p for p in FORBIDDEN), f"{f.name}: .{name}("


def _snapshot():
    import rby1_sdk as rby
    from rby1_mcp.robot import ReadOnlyRobot
    r = ReadOnlyRobot(ADDRESS).robot
    st = r.get_state()
    cm = r.get_control_manager_state()
    return (r.is_power_on(".*"), r.is_servo_on(".*"), str(cm.state), str(cm.control_state),
            st.tool_flange_right.output_voltage, st.tool_flange_left.output_voltage,
            tuple(js.power_on for js in st.joint_states))


def _reachable():
    import rby1_sdk as rby
    return rby.create_robot(ADDRESS, "a").connect()


@pytest.mark.skipif(not _reachable(), reason=f"no RPC at {ADDRESS}")
def test_tools_over_stdio_leave_state_unchanged():
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client

    before = _snapshot()
    params = StdioServerParameters(command=sys.executable,
                                   args=["-m", "rby1_mcp", "--address", ADDRESS],
                                   cwd=str(SRC.parent))

    async def run():
        async with stdio_client(params) as (rd, wr), ClientSession(rd, wr) as s:
            await s.initialize()
            tools = {t.name: t for t in (await s.list_tools()).tools}
            assert all(n.startswith("rby1_") for n in tools)
            assert all(t.annotations.readOnlyHint and not t.annotations.destructiveHint
                       for t in tools.values())
            out, errors = {}, {}
            for name in tools:
                res = await s.call_tool(name, {})
                if res.isError:
                    errors[name] = res.content[0].text
                else:
                    out[name] = json.loads(res.content[0].text)
            res = await s.call_tool("rby1_get_joint_states",
                                    {"group": "right_arm", "response_format": "detailed"})
            out["right_arm"] = json.loads(res.content[0].text)
            bad = await s.call_tool("rby1_get_parameters", {"name_contains": "no_such_param_xyz"})
            res = await s.call_tool("rby1_get_parameters", {"name_contains": "pass"})
            out["secret_params"] = {} if res.isError else json.loads(res.content[0].text)
            return out, errors, bad

    out, errors, bad = asyncio.run(run())
    # The gripper read is the only tool allowed to fail here (tool flange off / not on the UPC),
    # and its error must say what to do.
    assert set(errors) <= {"rby1_read_gripper_motors"}, errors
    for msg in errors.values():
        assert "12 V" in msg or "UPC" in msg or "in use" in msg, msg
    assert bad.isError and "empty filter" in bad.content[0].text
    assert all(v == "<redacted>" for v in out["secret_params"].values()), "secret leaked"
    assert out["rby1_get_robot_info"]["robot_model"] in ("A", "M")
    assert out["rby1_check_health"]["findings"]
    assert len(out["right_arm"]["joints"]) == 7 and "torque_Nm" in out["right_arm"]["joints"][0]
    assert _snapshot() == before
