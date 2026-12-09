"""
Run DC_LAB Robotic Studio with a SIMULATED DCLabRobot 0.4.0 board - no hardware needed.

    python tools/simulated_board.py            # opens http://localhost:8000/#/hardware
    python tools/simulated_board.py --port 8080 --no-browser
    python tools/simulated_board.py --lab      # opens the Motor lab directly
    python tools/simulated_board.py --calibrate --miswired
                                               # calibration wizard, with wiring mistakes to find:
                                               #   Base Yaw: motor coil reversed + real gear 5.2 (config 5)
                                               #   Shoulder: joint encoder A/B swapped
                                               #   Elbow:    motor encoder A/B swapped

The simulated board speaks the real protocol (HELLO, CONFIG, ENABLE, POS, TEL, GAINS, ...)
and simulates the physics, so the Motor lab graphs, PID tuning and step tests behave
like real hardware:

  Base Yaw        stepper driven by the ESP32 (Step/Dir), AS5047 on the motor, AS5600 on
                  the joint, 5:1 gearbox with backlash   -> encoder comparison
  Shoulder Pitch  ODrive on CAN + quadrature joint encoder, 10:1 gearbox with backlash
  Elbow Pitch     DC motor on an H-bridge driven by the ESP32, quadrature motor encoder, 30:1
  Forearm/Wrist/Tool  ODrive on CAN, motor encoder only

The local PID and motion profile are the same algorithm as the firmware (DCLabLocalMotor.cpp).
While a joint is disabled, the simulation pretends someone moves the robot by hand.
"""

import argparse
import asyncio
import math
import random
import sys
import time
import webbrowser
from pathlib import Path
from typing import Any, Dict, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from aiohttp import web  # noqa: E402

from backend import server  # noqa: E402
from backend.devices import dclab_protocol  # noqa: E402

TWO_PI = 2.0 * math.pi
PHYSICS_DT = 0.001          # 1 kHz, like the firmware control loop
MAX_LOCAL_MOTORS = 4


def default_config() -> Dict[str, Any]:
    return {
        "v": 2,
        "board": "esp32",
        "can": {"type": "twai", "tx": 5, "rx": 4, "bitrate": 500000, "xcvr": "SN65HVD230"},
        "spi": {"sck": 18, "miso": 19, "mosi": 23},
        "i2c": {"sda": 21, "scl": 22},
        "joints": [
            {"name": "Base Yaw", "drv": {"type": "stepdir", "step": 25, "dir": 26, "en": 27, "spr": 3200},
             "menc": {"type": "as5047", "cs": 15}, "enc": {"type": "as5600"},
             "pid": {"kp": 20, "ki": 0, "kd": 0, "kff": 1, "imax": 5, "omax": 39},
             "fb": "motor", "gear": 5, "dir": 1, "min": -2.6, "max": 2.6, "vmax": 3.0, "amax": 20, "ferr": 0.3},
            {"name": "Shoulder Pitch", "drv": {"type": "odrive_can", "node": 1},
             "enc": {"type": "quadrature", "a": 32, "b": 33, "cpr": 4000}, "gear": 10, "dir": 1,
             "min": -1.5, "max": 1.9, "vmax": 2.0, "amax": 8},
            {"name": "Elbow Pitch", "drv": {"type": "dc", "mode": "pwm_dir", "pwm": 13, "dir": 14, "hz": 20000},
             "menc": {"type": "quadrature", "a": 34, "b": 35, "cpr": 1200}, "enc": {"type": "driver"},
             "pid": {"kp": 0.5, "ki": 0.5, "kd": 0.01, "kff": 0, "imax": 0.5, "omax": 1.0},
             "fb": "motor", "gear": 30, "dir": 1, "min": -2.4, "max": 0.5, "vmax": 2.5, "amax": 15, "ferr": 0.5},
            {"name": "Forearm Roll", "drv": {"type": "odrive_can", "node": 3}, "enc": {"type": "driver"}, "gear": 1, "dir": 1},
            {"name": "Wrist Pitch", "drv": {"type": "odrive_can", "node": 4}, "enc": {"type": "driver"}, "gear": 1, "dir": 1},
            {"name": "Tool Roll", "drv": {"type": "odrive_can", "node": 5}, "enc": {"type": "driver"}, "gear": 1, "dir": 1},
        ],
    }


def check_config(cfg: Dict[str, Any]) -> Optional[str]:
    """The main checks of DCLabConfig.cpp (the real board checks pins too)."""
    joints = cfg.get("joints") or []
    if not joints:
        return "no joints defined"
    if len(joints) > 8:
        return "too many joints (max 8)"
    nodes, names, local = set(), set(), 0
    for j in joints:
        name = j.get("name") or ""
        label = f"joint '{name}'"
        if not 1 <= len(name) <= 15:
            return "joint name must be 1-15 characters"
        if name in names:
            return f"{label}: name used twice"
        names.add(name)
        drv = (j.get("drv") or {}).get("type", "none")
        if drv == "odrive_can":
            node = j["drv"].get("node")
            if node in nodes:
                return f"{label}: CAN node id {node} is used by two joints"
            nodes.add(node)
        elif drv in ("stepdir", "dc"):
            local += 1
            if drv == "stepdir" and not (j["drv"].get("spr") or 0) > 0:
                return f"{label}: steps per motor revolution must be > 0 (e.g. 200 x 16 = 3200)"
        elif drv == "servo":
            # RC servo (DCLabRobot 0.4): signal pin only, position loop inside the servo
            local += 1
            d = j["drv"]
            if not isinstance(d.get("pin"), int) or d["pin"] < 0:
                return f"{label}: servo signal pin missing"
            lo, hi = d.get("min_us", 1000), d.get("max_us", 2000)
            if lo < 400 or hi > 2600 or lo >= hi:
                return f"{label}: servo pulse must be 400-2600 us with min < max"
            if not 0 < d.get("range", 1.5708) <= 6.2832:
                return f"{label}: servo travel must be 0-2 pi rad"
            if (j.get("menc") or {}).get("type", "none") not in ("none", None):
                return f"{label}: an RC servo closes its loop inside - no motor encoder"
            if j.get("fb") == "joint":
                return f"{label}: an RC servo cannot follow an external encoder"
        elif drv != "none":
            return f"{label}: unknown driver '{drv}'"
        menc = (j.get("menc") or {}).get("type", "none")
        enc = (j.get("enc") or {}).get("type", "driver" if drv != "none" else "none")
        if menc not in ("none", None) and drv not in ("stepdir", "dc", "servo"):
            return f"{label}: a motor encoder is only used with a Step/Dir or DC motor"
        if drv == "dc" and menc in ("none", None) and not (j.get("fb") == "joint" and enc not in ("none", "driver")):
            return f"{label}: a DC motor needs an encoder (motor encoder, or a joint encoder with feedback 'joint')"
        if drv == "none" and enc in ("none", "driver"):
            return f"{label}: needs a motor driver or an encoder"
        if j.get("fb") == "joint" and (drv not in ("stepdir", "dc") or enc in ("none", "driver")):
            return f"{label}: feedback 'joint' needs a Step/Dir or DC motor and a joint encoder"
    if local > MAX_LOCAL_MOTORS:
        return f"too many ESP32-driven motors (max {MAX_LOCAL_MOTORS})"
    return None


# ---------------------------------------------------------------- firmware algorithms (ported)
class Pid:
    """Same as firmware DCLabPid.cpp."""

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, kff=0.0, imax=1e9, omax=1e9):
        self.kp, self.ki, self.kd, self.kff, self.imax, self.omax = kp, ki, kd, kff, imax, omax
        self.reset(0.0)

    def reset(self, measured: float) -> None:
        self.integral = 0.0
        self.previous = measured
        self.derivative = 0.0
        self.output = 0.0

    def update(self, setpoint: float, measured: float, vel_sp: float, dt: float) -> float:
        error = setpoint - measured
        raw = (measured - self.previous) / dt
        self.derivative += (raw - self.derivative) * (dt / (dt + 0.003))
        self.previous = measured
        limit = abs(self.omax)
        unclamped = self.kp * error + self.integral - self.kd * self.derivative + self.kff * vel_sp
        pushing_out = (unclamped > limit and error > 0) or (unclamped < -limit and error < 0)
        if self.ki != 0 and not pushing_out:
            self.integral = max(-abs(self.imax), min(abs(self.imax), self.integral + self.ki * error * dt))
        if self.ki == 0:
            self.integral = 0.0
        out = self.kp * error + self.integral - self.kd * self.derivative + self.kff * vel_sp
        self.output = max(-limit, min(limit, out))
        return self.output


def advance_profile(setpoint, velocity, goal, max_vel, accel, dt):
    """Trapezoidal setpoint, same as LocalMotor::advanceSetpoint (position mode)."""
    remaining = goal - setpoint
    if abs(remaining) < 1e-6 and abs(velocity) < 1e-4:
        return goal, 0.0
    desired = math.copysign(min(max_vel, math.sqrt(2 * accel * abs(remaining))), remaining)
    velocity += max(-accel * dt, min(accel * dt, desired - velocity))
    step = velocity * dt
    if (remaining > 0 and step >= remaining) or (remaining < 0 and step <= remaining):
        return goal, 0.0
    return setpoint + step, velocity


def quantize(value: float, counts_per_rev: int) -> float:
    q = TWO_PI / counts_per_rev
    return round(value / q) * q


# ---------------------------------------------------------------- one simulated joint
MISWIRED = {
    0: {"motor": -1, "gear": 5.2},   # stepper coil pair swapped, real belt ratio 5.2
    1: {"jenc": -1},                  # joint encoder A/B swapped
    2: {"menc": -1},                  # DC motor encoder A/B swapped
}


class SimJoint:
    """One joint. Physical truth (motor_pos, joint_pos, wiring) is kept apart from what the
    configuration believes (gear, directions, offsets), like on a real robot."""

    def __init__(self, cfg: Dict[str, Any], index: int, rng: random.Random, wiring: Optional[Dict[str, float]] = None):
        self.cfg = cfg
        self.index = index
        self.rng = rng
        wiring = wiring or {}
        self.wire_motor = float(wiring.get("motor", 1))   # physical motor direction vs the command
        self.wire_menc = float(wiring.get("menc", 1))     # motor encoder counting direction
        self.wire_jenc = float(wiring.get("jenc", 1))     # joint encoder counting direction
        drv = cfg.get("drv") or {}
        self.driver = drv.get("type", "none")
        self.dc_mode = drv.get("mode", "pwm_dir")
        self.gear = float(cfg.get("gear") or 1.0)
        self.direction = -1.0 if (cfg.get("dir") or 1) < 0 else 1.0
        self.offset = float(cfg.get("offset") or 0.0)
        self.min = cfg.get("min")
        self.max = cfg.get("max")
        self.vmax = float(cfg.get("vmax") or 0.0)
        self.amax = float(cfg.get("amax") or 0.0)
        self.enc = (cfg.get("enc") or {}).get("type", "driver" if self.driver != "none" else "none")
        self.menc = (cfg.get("menc") or {}).get("type", "none")
        self.feedback = cfg.get("fb", "motor")
        self.has_jenc = self.enc in ("quadrature", "as5047", "as5600")
        self.jenc_cpr = {"quadrature": int((cfg.get("enc") or {}).get("cpr") or 4000), "as5047": 16384, "as5600": 4096}.get(self.enc, 16384)
        self.menc_cpr = {"quadrature": int((cfg.get("menc") or {}).get("cpr") or 4000), "as5047": 16384, "as5600": 4096}.get(self.menc, 16384)
        # Gearbox backlash (joint rad) between the motor side and the joint encoder
        self.backlash = 0.012 if self.has_jenc and self.driver != "none" else 0.0

        self.true_gear = float(wiring.get("gear", self.gear))
        self.motor_rev = bool(drv.get("rev"))
        self.menc_rev = bool((cfg.get("menc") or {}).get("rev"))
        self.enc_rev = bool((cfg.get("enc") or {}).get("rev"))
        home = cfg.get("home")
        self.home = float(home) if isinstance(home, (int, float)) and not isinstance(home, bool) else None
        self.synced = False
        self.hand = True
        self.test: Optional[Dict[str, Any]] = None
        self.test_result: Optional[Dict[str, Any]] = None
        self.test_aborted = False
        self.steps = 0.0            # open-loop stepper: counted position (motor rad, logical)

        self.motor_pos = 0.0        # physical motor angle (rad)
        self.motor_vel = 0.0
        self.joint_pos = 0.0        # physical output angle (joint rad)
        self.jenc_zero = float((cfg.get("enc") or {}).get("zero") or 0.0)
        self.enabled = False
        self.fault: Optional[tuple] = None
        self.out = 0.0

        # RC servo (open loop here: the servo's own loop follows the pulse with a short lag)
        self.servo_range = float(drv.get("range", 1.5708)) if self.driver == "servo" else 0.0

        # ESP32 local control (stepper / DC)
        pid = cfg.get("pid") or {}
        if self.driver == "stepdir":
            spr = float(drv.get("spr") or 3200)
            self.spr = spr
            omax = 20000 * TWO_PI / spr
            self.pid = Pid(pid.get("kp", 20.0), pid.get("ki", 0.0), pid.get("kd", 0.0), pid.get("kff", 1.0), pid.get("imax", 1e9), min(pid.get("omax", omax), omax))
        else:
            self.pid = Pid(pid.get("kp", 0.5), pid.get("ki", 0.5), pid.get("kd", 0.01), pid.get("kff", 0.0), pid.get("imax", 0.5), pid.get("omax", 1.0))
        self.closed_loop = self.driver == "dc" or (self.driver != "servo" and (self.menc != "none" or self.feedback == "joint"))
        self.mode = "position"
        self.goal = 0.0
        self.goal_vel = 0.0
        self.sp = 0.0
        self.sp_vel = 0.0
        self.max_vel = self.vmax * self.gear if self.vmax > 0 else (3.0 if self.driver == "servo" else 20.0)
        self.max_acc = self.amax * self.gear if self.amax > 0 else (30.0 if self.driver == "servo" else 200.0)
        ferr = cfg.get("ferr")
        self.ferr = float(ferr if ferr is not None else (0.5 if self.local else 0.0)) * self.gear
        self.ferr_time = 0.0

        # ODrive cascaded loop (turns)
        self.pos_gain = 20.0
        self.vel_gain = 0.16
        self.vel_int_gain = 0.32
        self.gains_set = {"pos_gain": None, "vel_gain": None, "vel_int_gain": None}
        self.od_mode = "velocity"       # velocity | position
        self.od_input = "ramp"          # trap | passthrough | ramp
        self.od_input_pos = 0.0         # turns
        self.od_input_vel = 0.0
        self.od_sp = 0.0
        self.od_sp_vel = 0.0
        self.od_integrator = 0.0
        self.od_traj_vel = (self.vmax * self.gear / TWO_PI) if self.vmax > 0 else 4.0
        self.od_traj_acc = (self.amax * self.gear / TWO_PI) if self.amax > 0 else 10.0

    # ---- helpers
    @property
    def local(self) -> bool:
        return self.driver in ("stepdir", "dc", "servo")

    @property
    def has_motor(self) -> bool:
        return self.driver != "none"

    def control_kind(self) -> str:
        if self.driver == "odrive_can":
            return "odrive"
        if self.local:
            return "pid" if self.closed_loop else "open"
        return "none"

    @property
    def motor_sign(self) -> float:
        """Physical motor motion per unit of logical command (wiring x 'reverse motor')."""
        return self.wire_motor * (-1.0 if self.motor_rev else 1.0) if self.local else 1.0

    @property
    def menc_sign(self) -> float:
        return self.wire_menc * (-1.0 if self.menc_rev else 1.0)

    @property
    def jenc_sign(self) -> float:
        return self.wire_jenc * (-1.0 if self.enc_rev else 1.0)

    @property
    def absolute_jenc(self) -> bool:
        return self.enc in ("as5047", "as5600")

    def motor_reading(self) -> float:
        """What the firmware's motor position() returns (motor rad, logical)."""
        if self.driver == "odrive_can":
            return quantize(self.motor_pos, self.menc_cpr)
        if self.menc != "none":
            return quantize(self.menc_sign * self.motor_pos, self.menc_cpr)
        if self.driver == "stepdir":
            return self.steps
        if self.driver == "servo":
            return self.sp          # no feedback from an RC servo: the commanded angle
        return 0.0                  # DC motor without motor encoder: no motor-side position

    def motor_side(self) -> Optional[float]:
        if not self.has_motor:
            return None
        return self.motor_reading() / (self.gear * self.direction) - self.offset

    def joint_shaft(self) -> float:
        return quantize(self.jenc_sign * self.joint_pos, self.jenc_cpr)

    def joint_encoder(self) -> Optional[float]:
        if not self.has_jenc:
            return None
        noise = self.rng.gauss(0.0, 0.0004) if self.enc == "as5600" else 0.0
        return self.joint_shaft() + noise - self.jenc_zero

    def position(self) -> Optional[float]:
        return self.joint_encoder() if self.has_jenc else self.motor_side()

    def velocity(self) -> float:
        if self.has_jenc:
            return self.jenc_sign * self.motor_vel / self.true_gear
        if not self.has_motor:
            return 0.0
        if self.driver == "odrive_can":
            logical = self.motor_vel
        elif self.menc != "none":
            logical = self.menc_sign * self.motor_vel
        else:
            logical = self.motor_sign * self.motor_vel
        return logical / (self.gear * self.direction)

    def target(self) -> Optional[float]:
        if not self.enabled:
            return None
        if self.local:
            return self.sp / (self.gear * self.direction) - self.offset
        if self.driver == "odrive_can" and self.od_mode == "position":
            return self.od_input_pos * TWO_PI / (self.gear * self.direction) - self.offset
        return None

    def control_measured(self) -> float:
        if self.feedback == "joint" and self.has_jenc:
            return (self.joint_encoder() + self.offset) * self.gear * self.direction
        return self.motor_reading()

    def to_motor(self, joint_rad: float) -> float:
        if self.min is not None and self.max is not None and self.min < self.max:
            joint_rad = max(self.min, min(self.max, joint_rad))
        return (joint_rad + self.offset) * self.gear * self.direction

    # ---- commands
    def align_to_joint_encoder(self) -> None:
        if self.has_motor and self.has_jenc:
            self.offset = self.motor_reading() / (self.gear * self.direction) - self.joint_encoder()

    def enable(self) -> None:
        if self.test:
            self.test = None
        if not self.enabled and self.absolute_jenc:
            self.align_to_joint_encoder()
        self.enabled = True
        self.hold_here()
        if self.driver == "odrive_can":
            self.od_mode, self.od_input = "velocity", "ramp"
            self.od_input_vel = 0.0
            self.od_integrator = 0.0

    def disable(self) -> None:
        self.enabled = False
        self.out = 0.0
        if self.test:
            self.test = None
            self.test_aborted = True

    def hold_here(self) -> None:
        here = self.control_measured()
        self.sp = self.goal = here
        self.sp_vel = self.goal_vel = 0.0
        self.mode = "position"
        self.pid.reset(here)
        self.ferr_time = 0.0

    def set_position(self, joint_rad: float, raw: bool) -> None:
        motor = self.to_motor(joint_rad)
        if self.local:
            self.mode = "position"
            self.goal = motor
            if raw:
                self.sp, self.sp_vel = motor, 0.0
        else:
            turns = motor / TWO_PI
            if self.od_mode != "position":
                self.od_sp, self.od_sp_vel = self.motor_pos / TWO_PI, 0.0
            self.od_mode = "position"
            self.od_input = "passthrough" if raw else "trap"
            self.od_input_pos = turns

    def set_velocity(self, joint_rad_s: float) -> None:
        if self.vmax > 0:
            joint_rad_s = max(-self.vmax, min(self.vmax, joint_rad_s))
        motor = joint_rad_s * self.gear * self.direction
        if self.local:
            self.mode = "velocity"
            self.goal_vel = max(-self.max_vel, min(self.max_vel, motor))
        else:
            self.od_mode, self.od_input = "velocity", "ramp"
            self.od_input_vel = motor / TWO_PI

    def zero_here(self, at: float = 0.0) -> None:
        self.synced = True
        if self.has_motor:
            self.offset = self.motor_reading() / (self.gear * self.direction) - at
        if self.has_jenc:
            self.jenc_zero = self.joint_shaft() - at
        if self.local:
            self.hold_here()

    def sync_at_startup(self) -> None:
        """Firmware Joint::syncAtStartup: absolute joint encoder -> align, else power-on pose."""
        self.synced = True
        if not self.has_motor:
            return
        if self.absolute_jenc:
            self.align_to_joint_encoder()
        elif self.home is not None:
            self.zero_here(self.home)

    def start_direction_test(self, amount: Optional[float], duty: Optional[float] = None) -> Optional[str]:
        if self.driver == "servo":
            return "an RC servo has no feedback to test: check its direction by eye (reverse it if needed)"
        if not self.local:
            return "the direction test is for motors driven by the ESP32 (an ODrive checks its own direction)"
        if self.enabled:
            return "disable the joint first: the test moves the motor open loop"
        if self.test:
            return "a direction test is already running"
        if self.driver == "stepdir":
            travel = max(0.05, min(3.0, abs(amount or 0.5)))
            self.test = {"t": 0.0, "dur": travel / 2.0, "out": 2.0, "cmd": travel, "travel": travel}
        else:
            travel = max(0.05, min(6.3, abs(amount or 0.5)))
            duty = max(0.05, min(0.8, abs(duty or 0.3)))
            self.test = {"t": 0.0, "dur": 0.6, "out": duty, "cmd": duty, "travel": travel}
        self.test["m0"] = self.motor_reading() if self.menc != "none" else None
        self.test["c0"] = self.control_measured()
        self.test["j0"] = self.joint_encoder()
        self.test_result = None
        self.test_aborted = False
        return None

    def run_direction_test(self, dt: float) -> None:
        test = self.test
        out = test["out"]
        if self.driver == "stepdir":
            self.motor_vel += (self.motor_sign * out - self.motor_vel) * min(1.0, dt / 0.004)
            self.steps += out * dt
        else:
            self.motor_vel += (self.motor_sign * out * 80.0 - self.motor_vel) * (dt / 0.05)
        self.motor_pos += self.motor_vel * dt
        self.update_gearbox()
        test["t"] += dt
        moved = None if test["m0"] is None else self.motor_reading() - test["m0"]
        done = test["t"] >= test["dur"] or (self.driver == "dc" and abs(self.control_measured() - test["c0"]) >= test["travel"])
        if done:
            self.motor_vel = 0.0
            j0, j1 = test["j0"], self.joint_encoder()
            self.test_result = {"cmd": test["cmd"], "menc": moved,
                                "jenc": (j1 - j0) if j0 is not None and j1 is not None else None}
            self.test = None
            self.hold_here()

    def set_calibration(self, c: Dict[str, Any]) -> Optional[str]:
        structural = any(k in c for k in ("gear", "dir", "rev", "erev", "mrev"))
        if structural and self.enabled:
            return "DISABLE_FIRST"
        if "gear" in c and not (isinstance(c["gear"], (int, float)) and c["gear"] > 0):
            return "gear must be > 0"
        if ("rev" in c or "mrev" in c) and not self.local:
            return "rev / mrev are for ESP32-driven motors (an ODrive sets its direction itself)"
        if "mrev" in c and self.menc == "none":
            return "this motor has no motor encoder"
        if ("erev" in c or "ezero" in c) and not self.has_jenc:
            return "this joint has no joint encoder"
        if "min" in c or "max" in c:
            lo, hi = float(c.get("min", 0.0)), float(c.get("max", 0.0))
            if not (lo < hi or (lo == 0.0 and hi == 0.0)):
                return "limits need min < max (0, 0 = no limits)"
            self.min, self.max = (lo, hi) if lo < hi else (None, None)
        if "gear" in c:
            self.gear = float(c["gear"])
            self.max_vel = self.vmax * self.gear if self.vmax > 0 else 20.0
            self.max_acc = self.amax * self.gear if self.amax > 0 else 200.0
            ferr = self.cfg.get("ferr")
            self.ferr = float(ferr if ferr is not None else (0.5 if self.local else 0.0)) * self.gear
        if "dir" in c:
            self.direction = -1.0 if c["dir"] < 0 else 1.0
        if "home" in c:
            self.home = None if isinstance(c["home"], bool) else float(c["home"])
        if "rev" in c:
            self.motor_rev = bool(c["rev"])
        if "mrev" in c:
            self.menc_rev = bool(c["mrev"])
        if "erev" in c:
            self.enc_rev = bool(c["erev"])
        if "ezero" in c:
            self.jenc_zero = float(c["ezero"])
        if "offset" in c:
            self.offset = float(c["offset"])
        if self.local and not self.enabled:
            self.hold_here()
        return None

    def write_calibration(self, item: Dict[str, Any]) -> None:
        """Firmware Robot::saveWebCalibration."""
        item["gear"] = self.gear
        item["dir"] = -1 if self.direction < 0 else 1
        item["offset"] = self.offset
        if self.min is not None and self.max is not None and self.min < self.max:
            item["min"], item["max"] = self.min, self.max
        else:
            item.pop("min", None)
            item.pop("max", None)
        if self.home is not None:
            item["home"] = self.home
        else:
            item.pop("home", None)
        if self.has_jenc:
            enc = item.setdefault("enc", {})
            enc["zero"] = self.jenc_zero
            if self.enc_rev:
                enc["rev"] = True
            else:
                enc.pop("rev", None)
        if self.local:
            drv = item.setdefault("drv", {})
            if self.motor_rev:
                drv["rev"] = True
            else:
                drv.pop("rev", None)
            if self.menc != "none":
                menc = item.setdefault("menc", {})
                if self.menc_rev:
                    menc["rev"] = True
                else:
                    menc.pop("rev", None)

    def gains(self) -> Dict[str, Any]:
        if self.driver == "odrive_can":
            return dict(self.gains_set)
        if self.driver == "servo":
            return {}
        p = self.pid
        return {"kp": p.kp, "ki": p.ki, "kd": p.kd, "kff": p.kff, "imax": p.imax, "omax": p.omax}

    def set_gains(self, g: Dict[str, float]) -> Optional[str]:
        if self.driver == "odrive_can":
            if ("vel_gain" in g) != ("vel_int_gain" in g) and None in (self.gains_set["vel_gain"], self.gains_set["vel_int_gain"]):
                return "ODrive sets vel_gain and vel_int_gain together: give both"
            for name in ("pos_gain", "vel_gain", "vel_int_gain"):
                if name in g:
                    if g[name] < 0:
                        return "gains must be numbers >= 0"
                    setattr(self, name, g[name])
                    self.gains_set[name] = g[name]
            return None
        if not self.local:
            return "this motor has no adjustable gains"
        if self.driver == "servo":
            return "RC servo: the position loop is inside the servo"
        if not self.closed_loop:
            return "open-loop stepper: add a motor encoder to use PID"
        values = {k: g.get(k, getattr(self.pid, k)) for k in ("kp", "ki", "kd", "kff", "imax", "omax")}
        if min(values["kp"], values["ki"], values["kd"], values["imax"]) < 0 or values["omax"] <= 0:
            return "gains and limits must be >= 0 (omax > 0)"
        if self.driver == "dc" and values["omax"] > 1.0:
            return "DC motor: omax is a duty, at most 1.0"
        for k, v in values.items():
            setattr(self.pid, k, v)
        return None

    # ---- physics (one 1 ms step)
    def physics(self, dt: float, hand_t: float) -> Optional[tuple]:
        """Returns a (code, text) fault when one is raised in this step."""
        if not self.has_motor:
            self.joint_pos = 0.6 * math.sin(hand_t * 0.5 + self.index)
            return None
        if not self.synced:
            self.sync_at_startup()
        if self.test:
            self.run_direction_test(dt)
            return None
        if not self.enabled:
            # Someone moves the robot by hand (smoothly): the motor side follows, the joint lags by the backlash
            self.motor_vel = 0.7 * 0.55 * math.cos(hand_t * 0.55 + self.index * 1.1) * self.true_gear if self.hand else 0.0
            self.motor_pos += self.motor_vel * dt
            self.update_gearbox()
            if self.local:
                self.hold_here()
            return None

        if self.local:
            fault = self.local_control(dt)
        else:
            fault = None
            self.odrive_control(dt)
        self.update_gearbox()
        return fault

    def update_gearbox(self) -> None:
        motor_side = self.motor_pos / self.true_gear
        half = self.backlash / 2.0
        if motor_side - self.joint_pos > half:
            self.joint_pos = motor_side - half
        elif motor_side - self.joint_pos < -half:
            self.joint_pos = motor_side + half

    def servo_control(self, dt: float) -> None:
        half = self.servo_range / 2.0
        self.sp, self.sp_vel = advance_profile(self.sp, self.sp_vel, max(-half, min(half, self.goal)), self.max_vel, self.max_acc, dt)
        target = self.motor_sign * self.sp
        self.motor_vel = max(-6.0, min(6.0, (target - self.motor_pos) / 0.06))   # servo lag ~60 ms, ~6 rad/s
        self.motor_pos += self.motor_vel * dt
        self.out = self.sp

    def local_control(self, dt: float) -> Optional[tuple]:
        if self.driver == "servo":
            self.servo_control(dt)
            return None
        if self.mode == "velocity":
            change = max(-self.max_acc * dt, min(self.max_acc * dt, self.goal_vel - self.sp_vel))
            self.sp_vel += change
            self.sp += self.sp_vel * dt
            self.goal = self.sp
        else:
            self.sp, self.sp_vel = advance_profile(self.sp, self.sp_vel, self.goal, self.max_vel, self.max_acc, dt)
        measured = self.control_measured()
        if self.closed_loop:
            out = self.pid.update(self.sp, measured, self.sp_vel, dt)
            if self.ferr > 0 and abs(self.sp - measured) > self.ferr:
                self.ferr_time += dt
                if self.ferr_time > 0.05:
                    self.disable()
                    self.fault = ("FOLLOWING_ERROR", "position error too large (stalled, blocked or wrong direction)")
                    return self.fault
            else:
                self.ferr_time = 0.0
        else:
            out = self.sp_vel + 20.0 * (self.sp - measured)

        if self.driver == "stepdir":
            limit = 20000 * TWO_PI / self.spr
            out = max(-limit, min(limit, out))
            # The rotor follows the step rate with a short lag (rotor inertia)
            self.motor_vel += (self.motor_sign * out - self.motor_vel) * min(1.0, dt / 0.004)
            self.steps += out * dt
        else:
            out = max(-1.0, min(1.0, out))
            torque = 0.0 if abs(out) < 0.04 else out        # H-bridge + friction deadband
            self.motor_vel += (self.motor_sign * torque * 80.0 - self.motor_vel) * (dt / 0.05)
        self.out = out
        self.motor_pos += self.motor_vel * dt
        return None

    def odrive_control(self, dt: float) -> None:
        pos_t = self.motor_pos / TWO_PI
        vel_t = self.motor_vel / TWO_PI
        feedforward = 0.0
        if self.od_mode == "position":
            if self.od_input == "trap":
                self.od_sp, self.od_sp_vel = advance_profile(self.od_sp, self.od_sp_vel, self.od_input_pos,
                                                             self.od_traj_vel, self.od_traj_acc, dt)
                feedforward = self.od_sp_vel
            else:
                self.od_sp, self.od_sp_vel = self.od_input_pos, 0.0
            vel_cmd = self.pos_gain * (self.od_sp - pos_t) + feedforward
        else:
            vel_cmd = self.od_input_vel
        vel_cmd = max(-10.0, min(10.0, vel_cmd))
        verr = vel_cmd - vel_t
        self.od_integrator = max(-0.5, min(0.5, self.od_integrator + self.vel_int_gain * verr * dt))
        torque = max(-0.5, min(0.5, self.vel_gain * verr + self.od_integrator))
        accel = (torque - 0.002 * vel_t) / 0.004          # inertia 0.004 Nm/(turn/s^2)
        vel_t += accel * dt
        self.motor_vel = vel_t * TWO_PI
        self.motor_pos += self.motor_vel * dt
        self.out = torque

    def tel_row(self) -> List[Any]:
        def r(v, n):
            return None if v is None or not math.isfinite(v) else round(v, n)

        flags = 0
        online = True
        if online:
            flags |= 1
        if self.enabled:
            flags |= 2
        if self.has_motor:
            flags |= 4
        if self.fault:
            flags |= 8
        if self.local:
            flags |= 16
        state = (8 if self.enabled else 1) if self.has_motor else -1
        error = (1 if self.fault[0] == "FOLLOWING_ERROR" else 2) if self.fault else 0
        out = self.out if self.local else None
        return [r(self.position(), 4), r(self.velocity(), 3), state, error, flags,
                r(self.motor_side(), 4), r(self.joint_encoder(), 4), r(self.target(), 4), r(out, 3)]


# ---------------------------------------------------------------- the board
class SimulatedBoard:
    """Stands in for the serial transport: write() receives studio frames, emit() answers."""

    kind = "simulated"

    def __init__(self, manager, seed: int = 7, miswired: bool = False, hand: bool = True):
        self.manager = manager
        self.miswired = miswired    # physical wiring mistakes for the calibration wizard (MISWIRED)
        self.hand = hand            # disabled joints are moved "by hand"
        # The device manager writes from a worker thread: handle frames on the event loop,
        # in step with the physics (and so call_later works for the simulated restart).
        try:
            self.loop: Optional[asyncio.AbstractEventLoop] = asyncio.get_running_loop()
        except RuntimeError:
            self.loop = None
        self.rng = random.Random(seed)
        self.bytes_rx = 0
        self.bytes_tx = 0
        self.closed = False
        self.studio_enabled = False
        self.tel_period = 0.05
        self.sim_time = 0.0
        self.next_tel = 0.0
        self.pending_tests: Dict[int, Any] = {}
        self.apply_config(default_config())

    # ------------------------------------------------------------ transport API
    def write(self, data: bytes) -> None:
        self.bytes_tx += len(data)
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self.receive, data)
        else:
            self.receive(data)

    def receive(self, data: bytes) -> None:
        for line in data.decode("utf-8", errors="replace").splitlines():
            kind, message = dclab_protocol.decode(line)
            if kind == "frame":
                self.handle(message)

    def close(self) -> None:
        self.closed = True

    def later(self, seconds: float, fn) -> None:
        if self.loop is not None:
            self.loop.call_later(seconds, fn)
        else:
            fn()

    def describe(self):
        return {"transport": "simulated", "port": "SIMULATED"}

    # ------------------------------------------------------------ board model
    def apply_config(self, config) -> None:
        self.config = config
        self.joints = [SimJoint(j, i, self.rng, MISWIRED.get(i) if self.miswired else None) for i, j in enumerate(config["joints"])]
        for joint in self.joints:
            joint.hand = self.hand
        self.started = time.monotonic()

    def names(self) -> List[str]:
        return [j["name"] for j in self.config["joints"]]

    def emit(self, message) -> None:
        data = dclab_protocol.encode(message)
        self.bytes_rx += len(data)
        self.manager._on_data_threadsafe(data)

    def hello(self, seq=None) -> None:
        reply = {"t": "HELLO", "lib": "DCLabRobot", "ver": "0.4.0-sim", "proto": 2, "chip": self.config.get("board", "esp32"),
                 "src": "web", "ok": True, "tel_ms": int(self.tel_period * 1000), "joints": self.names(),
                 "ctl": [j.control_kind() for j in self.joints], "caps": ["gains", "dual_enc", "local", "tel_ext", "calib", "servo"]}
        if seq is not None:
            reply["re"] = seq
        self.emit(reply)

    def ack(self, seq, **extra) -> None:
        self.emit({"t": "ACK", "re": seq, **extra})

    def nack(self, seq, code, text) -> None:
        self.emit({"t": "NACK", "re": seq, "code": code, "msg": text})

    def joint_index(self, message, seq, required) -> int:
        j = message.get("j")
        if j is None:
            if required:
                self.nack(seq, "BAD_JOINT", "joint index 'j' is required")
                return -2
            return -1
        if not isinstance(j, int) or not 0 <= j < len(self.joints):
            self.nack(seq, "BAD_JOINT", "no joint with that index")
            return -2
        return j

    def handle(self, m) -> None:
        t, seq = m.get("t"), m.get("s")
        if t == "HB":
            return
        if t == "HELLO":
            self.hello(seq)
        elif t == "GET_CONFIG":
            self.emit({"t": "CONFIG", "re": seq, "src": "web", "cfg": self.config})
        elif t == "SET_CONFIG":
            error = check_config(m.get("cfg") or {})
            if error:
                self.nack(seq, "CONFIG", error)
                return
            self.ack(seq)
            self.apply_config(m["cfg"])
            self.later(0.6, self.hello)   # "restarted"
        elif t == "CLEAR_CONFIG":
            self.ack(seq)
            self.apply_config(default_config())
            self.later(0.6, self.hello)
        elif t == "ENABLE":
            j = self.joint_index(m, seq, False)
            if j == -2:
                return
            targets = [x for i, x in enumerate(self.joints) if j in (-1, i) and x.has_motor]
            if not targets:
                self.nack(seq, "NO_MOTOR", "that joint has no motor")
                return
            blocked = [x for x in targets if x.fault]
            for x in targets:
                if not x.fault:
                    x.enable()
            if len(blocked) == len(targets):
                self.nack(seq, "FAULT", f"clear the fault first: {blocked[0].fault[1]}")
                return
            self.studio_enabled = True
            self.ack(seq)
        elif t in ("DISABLE", "STOP"):
            j = -1 if t == "STOP" else self.joint_index(m, seq, False)
            if j == -2:
                return
            for i, x in enumerate(self.joints):
                if j in (-1, i):
                    x.disable()
            if j == -1:
                self.studio_enabled = False
            self.ack(seq)
        elif t == "CLEAR_FAULT":
            j = self.joint_index(m, seq, False)
            if j == -2:
                return
            for i, x in enumerate(self.joints):
                if j in (-1, i):
                    x.fault = None
            self.ack(seq)
        elif t in ("POS", "VEL"):
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            x = self.joints[j]
            value = m.get("v")
            if not x.has_motor:
                self.nack(seq, "NO_MOTOR", "that joint has no motor")
            elif not isinstance(value, (int, float)) or not math.isfinite(value):
                self.nack(seq, "BAD_VALUE", "'v' must be a number")
            elif not x.enabled:
                self.nack(seq, "NOT_ENABLED", "enable the joint first")
            else:
                if t == "POS":
                    x.set_position(float(value), bool(m.get("raw")))
                else:
                    x.set_velocity(float(value))
                if m.get("a", True):
                    self.ack(seq)
        elif t == "ZERO":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            x = self.joints[j]
            value = m.get("v")
            x.zero_here(float(value) if isinstance(value, (int, float)) else 0.0)
            extra = {"ezero": x.jenc_zero} if x.has_jenc else {}
            self.ack(seq, offset=x.offset, **extra)
        elif t == "TEST_DIR":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            x = self.joints[j]
            error = x.start_direction_test(m.get("amt"), m.get("duty"))
            if error:
                self.nack(seq, "NOT_LOCAL" if not x.local else "BUSY", error)
                return
            self.pending_tests[j] = seq
        elif t == "SET_CAL":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            x = self.joints[j]
            c = m.get("c")
            if not isinstance(c, dict):
                self.nack(seq, "BAD_VALUE", "missing calibration object 'c'")
                return
            error = x.set_calibration(c)
            if error == "DISABLE_FIRST":
                self.nack(seq, "DISABLE_FIRST", "disable the joint before changing gear ratio or directions")
                return
            if error:
                self.nack(seq, "BAD_VALUE", error)
                return
            saved = False
            if m.get("save"):
                x.write_calibration(self.config["joints"][j])
                saved = True
            extra = {"ezero": x.jenc_zero} if x.has_jenc else {}
            self.ack(seq, saved=saved, gear=x.gear, dir=-1 if x.direction < 0 else 1, offset=x.offset, **extra)
        elif t == "TEL_RATE":
            hz = float(m.get("hz") or 20)
            self.tel_period = 1.0 / max(1.0, min(hz, 200.0)) if hz > 0 else 0.0
            self.ack(seq)
        elif t == "SCAN":
            nodes = [{"id": j["drv"]["node"], "st": 8 if self.joints[i].enabled else 1, "err": 0}
                     for i, j in enumerate(self.config["joints"]) if j["drv"]["type"] == "odrive_can"]
            self.emit({"t": "SCAN", "re": seq, "can": bool(nodes), "nodes": nodes})
        elif t == "GET_GAINS":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            self.emit(self.gains_message(j, seq))
        elif t == "SET_GAINS":
            j = self.joint_index(m, seq, True)
            if j < 0:
                return
            x = self.joints[j]
            if not x.has_motor:
                self.nack(seq, "NO_MOTOR", "that joint has no motor")
                return
            g = m.get("g")
            if not isinstance(g, dict):
                self.nack(seq, "BAD_VALUE", "missing gains object 'g'")
                return
            error = x.set_gains({k: float(v) for k, v in g.items()})
            if error:
                self.nack(seq, "BAD_VALUE", error)
                return
            saved = False
            if m.get("save") and x.local:
                self.config["joints"][j]["pid"] = x.gains()
                saved = True
            self.ack(seq, saved=saved)
        else:
            self.nack(seq, "UNKNOWN", "unknown message type")

    def gains_message(self, j: int, seq) -> Dict[str, Any]:
        x = self.joints[j]
        drv = x.driver if x.driver in ("odrive_can", "stepdir", "servo") else x.dc_mode
        message = {"t": "GAINS", "re": seq, "j": j, "kind": x.control_kind(), "g": x.gains() if x.has_motor else {},
                   "drv": drv if x.has_motor else None, "gear": x.gear, "src": "web"}
        if x.local:
            message["fb"] = x.feedback
        return message

    # ------------------------------------------------------------ simulation loop
    def advance(self, seconds: float) -> None:
        """Run the physics for `seconds` and emit telemetry at the board's rate."""
        steps = max(1, int(round(seconds / PHYSICS_DT)))
        for _ in range(steps):
            self.sim_time += PHYSICS_DT
            hand_t = self.sim_time
            for joint in self.joints:
                fault = joint.physics(PHYSICS_DT, hand_t)
                if fault:
                    self.emit({"t": "FAULT", "j": joint.index, "code": fault[0], "msg": fault[1]})
                if joint.index in self.pending_tests and (joint.test_result or joint.test_aborted):
                    seq = self.pending_tests.pop(joint.index)
                    if joint.test_result:
                        drv = "stepdir" if joint.driver == "stepdir" else joint.dc_mode
                        self.emit({"t": "DIR", "re": seq, "j": joint.index, "drv": drv, **joint.test_result})
                    else:
                        self.nack(seq, "ABORTED", "direction test stopped before it finished")
                    joint.test_result = None
                    joint.test_aborted = False
            if self.tel_period > 0 and self.sim_time >= self.next_tel:
                self.next_tel = self.sim_time + self.tel_period
                self.emit({"t": "TEL", "ms": int(self.sim_time * 1000), "j": [j.tel_row() for j in self.joints]})

    def status(self) -> None:
        self.emit({"t": "STATUS", "up": int(self.sim_time * 1000), "en": self.studio_enabled, "ok": True, "bad": 0, "tdrop": 0,
                   "can": {"st": "running", "tx": 0, "rx": 0, "drop": 0, "txe": 0, "rxe": 0, "boff": 0},
                   "vbus": [24.0 if j.driver == "odrive_can" else None for j in self.joints]})

    async def run(self) -> None:
        last_status = 0.0
        last = time.monotonic()
        while not self.closed:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            self.advance(min(now - last, 0.2))
            last = now
            if now - last_status > 1.0:
                last_status = now
                self.status()


async def attach(manager, board: SimulatedBoard) -> None:
    """Plug the simulated board into the device manager as if a cable was connected."""
    async with manager._lock:
        manager._transport = board
        manager.state.update(state="connected", transport="simulated", port="SIMULATED", baud=921600, error=None,
                             device={"hint": "Simulated DCLabRobot 0.4.0 board", "description": "tools/simulated_board.py"})
    await manager.robot.on_connected()
    await manager._broadcast("device.state", manager.snapshot())
    asyncio.get_running_loop().call_later(0.3, board.hello)


async def main(port: int, open_browser: bool, page: str, miswired: bool) -> None:
    app = server.create_app()
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", port).start()

    manager = app["hub"].devices
    board = SimulatedBoard(manager, miswired=miswired)
    await attach(manager, board)
    task = asyncio.create_task(board.run())

    url = f"http://localhost:{port}/#/{page}"
    print(f"DC_LAB Robotic Studio v7.4 with a SIMULATED board{' (miswired)' if miswired else ''}: {url}  (Ctrl+C to stop)", flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        while True:
            await asyncio.sleep(3600)
    finally:
        task.cancel()
        await runner.cleanup()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="DC_LAB Robotic Studio with a simulated DCLabRobot board")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--lab", action="store_true", help="open the Motor lab")
    parser.add_argument("--calibrate", action="store_true", help="open the calibration wizard")
    parser.add_argument("--miswired", action="store_true", help="simulate wiring mistakes for the calibration wizard")
    args = parser.parse_args()
    page = "calibrate" if args.calibrate else "lab" if args.lab else "hardware"
    try:
        asyncio.run(main(args.port, not args.no_browser, page, args.miswired))
    except KeyboardInterrupt:
        print("\nStopped.")
