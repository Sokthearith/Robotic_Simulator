"""
WebSocket message protocol for DC_LAB Robotic Studio.

Every message in both directions is one JSON object:

    {"type": "<namespace.action>", "id": <optional request id>, "payload": {...}}

A reply to a browser request repeats that request's "id". Events pushed by the
backend (port changes, device state, incoming data) carry "id": null.
Errors are sent as {"type": "error", "id": <request id>, "payload": {"code", "message"}}.

The protocol is controller-agnostic: nothing here knows about ESP32, STM32,
Arduino, RP2040 or any firmware. Board-specific behaviour belongs behind the
Transport / adapter layer in backend/devices.
"""

import json
from typing import Any, Dict, Optional, Tuple

PROTOCOL_VERSION = 4

# Browser -> backend
CLIENT_MESSAGES = {
    "hello",              # {client: str}                      -> server.info
    "ping",               # {}                                 -> pong
    "session.get",        # {}                                 -> session.state
    "session.set",        # {robot_type: str}                  -> session.state (broadcast)
    "ports.list",         # {}                                 -> ports.result
    "device.connect",     # {transport: "serial", port, baud}  -> device.state (broadcast)
    "device.disconnect",  # {}                                 -> device.state (broadcast)
    "device.get",         # {}                                 -> device.state
    # DCLabRobot boards (firmware/DCLabRobot). Replies are "robot.reply".
    "robot.get",            # {}                                  -> robot state snapshot
    "robot.command",        # {cmd, joint?, value?}  enable|disable|stop|clear_fault|zero|position|velocity (rad, rad/s)
    "robot.config.get",     # {}                                  -> re-reads the board's hardware config
    "robot.config.apply",   # {config}                            -> board saves it and restarts
    "robot.config.clear",   # {}                                  -> board forgets the web config
    "robot.scan",           # {}                                  -> CAN node ids heard on the bus
    "robot.telemetry_rate", # {hz}
    # Motor lab (v7, DCLabRobot 0.3.0+)
    "robot.gains.get",      # {joint}                             -> {kind, gains, names, ...}
    "robot.gains.set",      # {joint, gains: {name: value}, save} -> applied (and saved) gains
    "robot.step_test",      # {joint, amplitude (rad), duration (s), return_to_start}
    # v7.1 calibration wizard (DCLabRobot 0.3.1, capability "calib")
    "robot.calib.test_direction",  # {joint, amount?, duty?}  open-loop test (motor rad travel) -> {motor_encoder, joint_encoder, ...}
    "robot.calib.set",             # {joint, cal: {gear, dir, offset, min, max, home, rev, erev, mrev, ezero}, save}
}

# Backend -> browser
SERVER_MESSAGES = {
    "server.info",
    "pong",
    "session.state",
    "ports.result",
    "ports.changed",
    "device.state",
    "device.log",
    "robot.state",        # library detected, hello, config, status, faults
    "robot.telemetry",    # {ms, joints: [{pos, vel, state, error, online, enabled, motor, fault}]}
    "robot.fault",        # {time, joint, joint_name, code, message}
    "robot.reply",
    "robot.samples",      # {ms: [...], joints: [{pos, vel, mpos, jpos, tgt, out, en}: [...]]} every 50 ms
    "robot.step_result",  # step-test record + metrics + tuning hints
    "error",
}


class ProtocolError(Exception):
    def __init__(self, code: str, message: str, msg_id: Any = None):
        super().__init__(message)
        self.code = code
        self.message = message
        self.msg_id = msg_id


def make_message(msg_type: str, payload: Optional[Dict[str, Any]] = None,
                 msg_id: Any = None) -> str:
    return json.dumps({"type": msg_type, "id": msg_id, "payload": payload or {}})


def make_error(code: str, message: str, msg_id: Any = None) -> str:
    return make_message("error", {"code": code, "message": message}, msg_id)


def parse_message(raw: str) -> Tuple[str, Any, Dict[str, Any]]:
    try:
        data = json.loads(raw)
    except ValueError as exc:
        raise ProtocolError("bad_json", f"Message is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ProtocolError("bad_message", "Message must be a JSON object")
    msg_id = data.get("id")  # kept on every error so the browser can match the reply
    msg_type = data.get("type")
    if not isinstance(msg_type, str):
        raise ProtocolError("bad_message", "Message needs a string 'type'", msg_id)
    if msg_type not in CLIENT_MESSAGES:
        raise ProtocolError("unknown_type", f"Unknown message type '{msg_type}'", msg_id)
    payload = data.get("payload") or {}
    if not isinstance(payload, dict):
        raise ProtocolError("bad_message", "'payload' must be an object", msg_id)
    return msg_type, msg_id, payload
