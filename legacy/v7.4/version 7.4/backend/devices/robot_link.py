"""
RobotLink: the DCLabRobot protocol on top of an open device connection.

The DeviceManager hands every received protocol frame to handle_frame(). This
class keeps the board's state (library info, hardware configuration, status,
latest telemetry, faults), answers requests with sequence numbers and sends a
heartbeat so the board's 500 ms watchdog only stops the motors when the studio
really goes silent.

Boards without the library never send frames: detected stays False and the
connection behaves exactly like a plain serial monitor.

Version 7 additions (library 0.3.0, protocol 2):
  - every telemetry sample is kept and sent to the browser in batches
    ("robot.samples") so the Motor lab can draw full-rate graphs;
  - telemetry rows carry the motor-side position, the joint-encoder position,
    the setpoint and the controller output (older boards simply omit them);
  - GET_GAINS / SET_GAINS for PID tuning and a step-response test.
"""

import asyncio
import math
import time
from collections import deque
from typing import Any, Awaitable, Callable, Dict, List, Optional

from ..analysis.step_response import find_step_time, step_metrics, tuning_hints
from . import dclab_protocol

Broadcast = Callable[[str, Dict[str, Any]], Awaitable[None]]
Writer = Callable[[bytes], Awaitable[None]]

HEARTBEAT_SECONDS = 0.2
HELLO_RETRY_SECONDS = 1.0
HELLO_ATTEMPTS = 6
TELEMETRY_BROADCAST_SECONDS = 0.05
SAMPLE_BATCH_MAX = 400          # samples kept between two broadcasts (200 Hz x 2 s worst case)
FAULT_HISTORY = 30
STEP_MAX_RAD = 1.6              # largest step-test amplitude accepted (about 90 deg)
STEP_FIELDS = ("pos", "tgt", "mpos", "jpos", "out")
GAIN_NAMES = {
    "pid": ("kp", "ki", "kd", "kff", "imax", "omax"),
    "odrive": ("pos_gain", "vel_gain", "vel_int_gain"),
}

CAL_NUMBERS = ("gear", "dir", "offset", "min", "max", "home", "ezero")
CAL_BOOLEANS = ("rev", "erev", "mrev")

COMMANDS = {
    # browser command -> (device type, needs joint, needs value)
    "enable": ("ENABLE", False, False),
    "disable": ("DISABLE", False, False),
    "stop": ("STOP", False, False),
    "clear_fault": ("CLEAR_FAULT", False, False),
    "zero": ("ZERO", True, False),
    "position": ("POS", True, True),
    "velocity": ("VEL", True, True),
}


class DeviceRequestError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


class RobotLink:
    def __init__(self, broadcast: Broadcast, writer: Writer):
        self._broadcast = broadcast
        self._write = writer
        self._seq = 0
        self._pending: Dict[int, asyncio.Future] = {}
        self._pending_kind: Dict[int, str] = {}
        self._tasks: List[asyncio.Task] = []
        self._last_telemetry_broadcast = 0.0
        self._sample_batch: List[Dict[str, Any]] = []
        self._sample_listeners: List[Callable[[Dict[str, Any]], None]] = []
        self.step_running = False
        self.on_restart_expected: Optional[Callable[[], None]] = None
        self._reset_state()

    # ------------------------------------------------------------------ state
    def _reset_state(self) -> None:
        self.connected = False
        self.detected = False
        self.hello: Dict[str, Any] = {}
        self.config: Optional[Dict[str, Any]] = None
        self.config_source: Optional[str] = None
        self.status: Dict[str, Any] = {}
        self.telemetry: Optional[Dict[str, Any]] = None
        self.faults: deque = deque(maxlen=FAULT_HISTORY)
        self.bad_frames = 0
        self.restarting = False

    def snapshot(self) -> Dict[str, Any]:
        return {
            "connected": self.connected,
            "detected": self.detected,
            "hello": self.hello,
            "config": self.config,
            "config_source": self.config_source,
            "status": self.status,
            "faults": list(self.faults),
            "bad_frames": self.bad_frames,
            "restarting": self.restarting,
        }

    async def _publish(self) -> None:
        await self._broadcast("robot.state", self.snapshot())

    # ------------------------------------------------------------- lifecycle
    async def on_connected(self) -> None:
        await self.on_disconnected(quiet=True)
        restarting = self.restarting
        self._reset_state()
        self.connected = True
        self.restarting = restarting
        self._tasks = [
            asyncio.create_task(self._hello_loop()),
            asyncio.create_task(self._heartbeat_loop()),
        ]
        await self._publish()

    async def on_disconnected(self, quiet: bool = False) -> None:
        for task in self._tasks:
            task.cancel()
        self._tasks = []
        for future in self._pending.values():
            if not future.done():
                future.set_exception(DeviceRequestError("disconnected", "Device disconnected"))
        self._pending.clear()
        self._pending_kind.clear()
        if not quiet:
            restarting = self.restarting
            self._reset_state()
            self.restarting = restarting
            await self._publish()

    async def _hello_loop(self) -> None:
        await asyncio.sleep(0.4)
        for _ in range(HELLO_ATTEMPTS):
            if self.detected:
                return
            try:
                await self._send({"t": "HELLO", "s": self._next_seq()})
            except Exception:
                return
            await asyncio.sleep(HELLO_RETRY_SECONDS)

    async def _heartbeat_loop(self) -> None:
        while True:
            await asyncio.sleep(HEARTBEAT_SECONDS)
            if self.detected:
                try:
                    await self._send({"t": "HB"})
                except Exception:
                    pass

    # ------------------------------------------------------------- incoming
    async def handle_frame(self, message: Dict[str, Any]) -> None:
        kind = message.get("t")
        reply_to = message.get("re")

        if kind == "TEL":
            self.telemetry = self._telemetry_payload(message)
            sample = {"ms": self.telemetry.get("ms"), "host": time.monotonic(), "joints": self.telemetry["joints"]}
            if len(self._sample_batch) < SAMPLE_BATCH_MAX:
                self._sample_batch.append(sample)
            for listener in list(self._sample_listeners):
                listener(sample)
            now = time.monotonic()
            if now - self._last_telemetry_broadcast >= TELEMETRY_BROADCAST_SECONDS:
                self._last_telemetry_broadcast = now
                await self._broadcast("robot.telemetry", self.telemetry)
                await self._flush_samples()
            return

        if kind == "HELLO":
            first = not self.detected
            self.detected = True
            self.restarting = False
            self.hello = {k: v for k, v in message.items() if k not in ("t", "re")}
            self._resolve(reply_to, message)
            await self._publish()
            if first or reply_to is None:
                self._tasks.append(asyncio.create_task(self._fetch_config()))
            return

        if kind == "CONFIG":
            self.config = message.get("cfg")
            self.config_source = message.get("src")
            self._resolve(reply_to, message)
            await self._publish()
            return

        if kind == "STATUS":
            self.status = {k: v for k, v in message.items() if k != "t"}
            await self._publish()
            return

        if kind == "FAULT":
            joint_index = message.get("j")
            names = self.hello.get("joints") or []
            fault = {
                "time": time.time(),
                "joint": joint_index,
                "joint_name": names[joint_index] if isinstance(joint_index, int) and 0 <= joint_index < len(names) else None,
                "code": message.get("code"),
                "message": message.get("msg"),
            }
            self.faults.appendleft(fault)
            await self._broadcast("robot.fault", fault)
            await self._publish()
            return

        if kind in ("ACK", "NACK", "SCAN", "GAINS", "DIR"):
            self._resolve(reply_to, message)

    def note_bad_frame(self) -> None:
        self.bad_frames += 1

    @staticmethod
    def _telemetry_payload(message: Dict[str, Any]) -> Dict[str, Any]:
        joints = []
        for row in message.get("j") or []:
            if not isinstance(row, list) or len(row) < 5:
                continue
            pos, vel, state, error, flags = row[:5]
            extra = list(row[5:9]) + [None] * (4 - len(row[5:9]))
            flags = int(flags or 0)
            joints.append({
                "pos": pos,
                "vel": vel,
                "state": state,
                "error": error,
                "online": bool(flags & 1),
                "enabled": bool(flags & 2),
                "motor": bool(flags & 4),
                "fault": bool(flags & 8),
                "local": bool(flags & 16),
                "mpos": extra[0],     # joint angle from the motor side (motor encoder / gear)
                "jpos": extra[1],     # joint encoder on the output
                "tgt": extra[2],      # current setpoint
                "out": extra[3],      # controller output (ESP32 PID: duty or rad/s)
            })
        return {"ms": message.get("ms"), "joints": joints}

    async def _flush_samples(self) -> None:
        """Send the samples collected since the last broadcast, column by column."""
        batch, self._sample_batch = self._sample_batch, []
        if not batch:
            return
        count = max(len(s["joints"]) for s in batch)
        joints = []
        for j in range(count):
            columns: Dict[str, List[Any]] = {k: [] for k in ("pos", "vel", "mpos", "jpos", "tgt", "out")}
            enabled: List[bool] = []
            for sample in batch:
                row = sample["joints"][j] if j < len(sample["joints"]) else {}
                for key in columns:
                    columns[key].append(row.get(key))
                enabled.append(bool(row.get("enabled")))
            columns["en"] = enabled
            joints.append(columns)
        await self._broadcast("robot.samples", {
            "ms": [s["ms"] for s in batch],
            "joints": joints,
        })

    def _resolve(self, reply_to: Any, message: Dict[str, Any]) -> None:
        if not isinstance(reply_to, int):
            return
        future = self._pending.pop(reply_to, None)
        kind = self._pending_kind.pop(reply_to, None)
        if future is None or future.done():
            return
        if message.get("t") == "ACK" and kind in ("SET_CONFIG", "CLEAR_CONFIG"):
            # Mark the restart now, before any later frame (the board's next HELLO) is handled
            self._expect_restart()
        if message.get("t") == "NACK":
            future.set_exception(DeviceRequestError(message.get("code") or "nack", message.get("msg") or "Device refused the command"))
        else:
            future.set_result(message)

    # ------------------------------------------------------------- outgoing
    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) % 65536
        return self._seq

    async def _send(self, message: Dict[str, Any]) -> None:
        await self._write(dclab_protocol.encode(message))

    async def request(self, kind: str, timeout: float = 1.5, **fields: Any) -> Dict[str, Any]:
        if not self.connected:
            raise DeviceRequestError("not_connected", "Connect to the board first.")
        if not self.detected:
            raise DeviceRequestError("no_library", "The board is not running the DCLabRobot library.")
        seq = self._next_seq()
        future = asyncio.get_running_loop().create_future()
        self._pending[seq] = future
        self._pending_kind[seq] = kind
        try:
            await self._send({"t": kind, "s": seq, **fields})
            return await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            raise DeviceRequestError("timeout", f"The board did not answer {kind}.")
        finally:
            self._pending.pop(seq, None)
            self._pending_kind.pop(seq, None)

    async def _fetch_config(self) -> None:
        try:
            await self.request("GET_CONFIG", timeout=2.0)
        except DeviceRequestError:
            pass

    # ------------------------------------------------------- browser actions
    async def command(self, cmd: str, joint: Any = None, value: Any = None) -> Dict[str, Any]:
        if cmd not in COMMANDS:
            raise DeviceRequestError("bad_value", f"Unknown command '{cmd}'")
        kind, needs_joint, needs_value = COMMANDS[cmd]
        fields: Dict[str, Any] = {}
        if joint is not None:
            if not isinstance(joint, int) or joint < 0:
                raise DeviceRequestError("bad_value", "joint must be a joint index")
            fields["j"] = joint
        elif needs_joint:
            raise DeviceRequestError("bad_value", "Choose a joint")
        if needs_value:
            try:
                number = float(value)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", "value must be a number")
            if not math.isfinite(number):
                raise DeviceRequestError("bad_value", "value must be a finite number")
            fields["v"] = number
        elif cmd == "zero" and value is not None:
            # optional: the current pose becomes this angle (rad) instead of 0
            try:
                number = float(value)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", "value must be a number")
            if not math.isfinite(number):
                raise DeviceRequestError("bad_value", "value must be a finite number")
            fields["v"] = number
        return await self.request(kind, **fields)

    async def apply_config(self, config: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(config, dict):
            raise DeviceRequestError("bad_value", "config must be an object")
        if len(dclab_protocol.encode({"t": "SET_CONFIG", "s": 0, "cfg": config})) > 1900:
            raise DeviceRequestError("too_large", "Configuration is too large for the board (shorten joint names).")
        return await self.request("SET_CONFIG", timeout=3.0, cfg=config)

    async def clear_config(self) -> Dict[str, Any]:
        return await self.request("CLEAR_CONFIG", timeout=3.0)

    def _expect_restart(self) -> None:
        self.restarting = True
        self.detected = False
        self.hello = {}
        self.config = None
        self.telemetry = None
        if self.on_restart_expected is not None:
            self.on_restart_expected()
        self._tasks.append(asyncio.create_task(self._publish()))

    async def scan(self) -> Dict[str, Any]:
        return await self.request("SCAN", timeout=2.0)

    async def set_telemetry_rate(self, hz: Any) -> Dict[str, Any]:
        try:
            rate = float(hz)
        except (TypeError, ValueError):
            raise DeviceRequestError("bad_value", "hz must be a number")
        return await self.request("TEL_RATE", hz=max(0.0, min(rate, 200.0)))

    # ------------------------------------------------------- tuning (v7)
    def _joint_index(self, joint: Any) -> int:
        names = self.hello.get("joints") or []
        if not isinstance(joint, int) or not 0 <= joint < max(len(names), 1):
            raise DeviceRequestError("bad_value", "Choose a joint of the connected board")
        return joint

    def supports(self, capability: str) -> bool:
        return capability in (self.hello.get("caps") or [])

    async def get_gains(self, joint: Any) -> Dict[str, Any]:
        index = self._joint_index(joint)
        if not self.supports("gains"):
            raise DeviceRequestError("old_library", "Update the board to DCLabRobot 0.3.0 or newer to tune gains.")
        reply = await self.request("GET_GAINS", j=index)
        return {
            "joint": index,
            "kind": reply.get("kind"),
            "driver": reply.get("drv"),
            "feedback": reply.get("fb"),
            "gear": reply.get("gear"),
            "source": reply.get("src"),
            "gains": reply.get("g") or {},
            "names": list(GAIN_NAMES.get(reply.get("kind"), ())),
        }

    async def set_gains(self, joint: Any, gains: Any, save: bool = False) -> Dict[str, Any]:
        index = self._joint_index(joint)
        if not isinstance(gains, dict) or not gains:
            raise DeviceRequestError("bad_value", "gains must be an object like {\"kp\": 1.0}")
        clean: Dict[str, float] = {}
        for name, value in gains.items():
            try:
                number = float(value)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", f"{name} must be a number")
            if not math.isfinite(number):
                raise DeviceRequestError("bad_value", f"{name} must be a finite number")
            clean[str(name)] = number
        reply = await self.request("SET_GAINS", timeout=2.0, j=index, g=clean, save=bool(save))
        result = await self.get_gains(index)
        result["saved"] = bool(reply.get("saved"))
        return result

    async def step_test(self, joint: Any, amplitude: Any, duration: Any = 1.5,
                        return_to_start: bool = True) -> Dict[str, Any]:
        """Command a step on one joint, record the response and compute the metrics."""
        index = self._joint_index(joint)
        try:
            amplitude = float(amplitude)
            duration = float(duration)
        except (TypeError, ValueError):
            raise DeviceRequestError("bad_value", "amplitude and duration must be numbers")
        if not (math.isfinite(amplitude) and 0 < abs(amplitude) <= STEP_MAX_RAD):
            raise DeviceRequestError("bad_value", f"Step amplitude must be between 0 and {math.degrees(STEP_MAX_RAD):.0f} deg")
        duration = max(0.3, min(duration, 10.0))
        if self.step_running:
            raise DeviceRequestError("busy", "A step test is already running")
        latest = (self.telemetry or {}).get("joints") or []
        if index >= len(latest) or not latest[index].get("motor"):
            raise DeviceRequestError("no_motor", "That joint has no motor")
        if not latest[index].get("enabled"):
            raise DeviceRequestError("not_enabled", "Enable the joint before the step test")
        # Measure the signal the controller really controls, in the frame POS commands use:
        # the joint encoder when the ESP32 PID follows it, else the motor side (when reported)
        gains = None
        try:
            gains = await self.get_gains(index) if self.supports("gains") else None
        except DeviceRequestError:
            gains = None
        feedback = (gains or {}).get("feedback")
        row = latest[index]
        if feedback == "joint" and isinstance(row.get("jpos"), (int, float)):
            signal = "jpos"
        elif isinstance(row.get("mpos"), (int, float)):
            signal = "mpos"
        else:
            signal = "pos"
        start = row.get(signal)
        if not isinstance(start, (int, float)):
            raise DeviceRequestError("no_feedback", "No position feedback from that joint yet")

        target = start + amplitude
        record: List[Dict[str, Any]] = []
        self.step_running = True

        def listener(sample: Dict[str, Any]) -> None:
            rows = sample["joints"]
            if index < len(rows):
                record.append({"ms": sample["ms"], "host": sample["host"], **{k: rows[index].get(k) for k in STEP_FIELDS}})

        self._sample_listeners.append(listener)
        try:
            await asyncio.sleep(0.25)                       # a little history before the step
            sent_host = time.monotonic()
            await self.request("POS", j=index, v=target, raw=True)
            await asyncio.sleep(duration)
        finally:
            self._sample_listeners.remove(listener)
            self.step_running = False
        if return_to_start:
            try:
                await self.request("POS", j=index, v=start)
            except DeviceRequestError:
                pass

        if len(record) < 5:
            raise DeviceRequestError("no_data", "Too few telemetry samples: raise the telemetry rate (100 Hz or more)")
        # Board clock (ms) when available, else the time the studio received the sample
        use_board = all(isinstance(r["ms"], (int, float)) for r in record)
        base = record[0]["ms"] / 1000.0 if use_board else record[0]["host"]
        times = [(r["ms"] / 1000.0 if use_board else r["host"]) - base for r in record]
        # Step instant: the board's setpoint reaching the target (exact); else the send time
        tolerance = max(abs(amplitude) * 0.02, 1e-4)
        t0 = find_step_time(times, [r["tgt"] for r in record], target, tolerance)
        if t0 is None:
            host_times = [r["host"] for r in record]
            later = [t for t, h in zip(times, host_times) if h >= sent_host]
            t0 = later[0] if later else times[0]
        metrics = step_metrics(times, [r[signal] for r in record], t0, start, target)
        joint_metrics = None
        if signal != "pos" and any(isinstance(r["jpos"], (int, float)) for r in record):
            # the joint output after the gearbox, for comparison (backlash shows up here)
            jstart = next((r["jpos"] for r in record if isinstance(r["jpos"], (int, float))), start)
            joint_metrics = step_metrics(times, [r["jpos"] for r in record], t0, jstart, jstart + amplitude)
        kind = (gains or {}).get("kind") or "pid"
        result = {
            "joint": index,
            "joint_name": (self.hello.get("joints") or [None] * (index + 1))[index],
            "start": start,
            "target": target,
            "amplitude": amplitude,
            "duration": duration,
            "t0": t0,
            "t": [round(t - t0, 4) for t in times],
            "pos": [r["pos"] for r in record],
            "tgt": [r["tgt"] for r in record],
            "mpos": [r["mpos"] for r in record],
            "out": [r["out"] for r in record],
            "metrics": metrics,
            "signal": {"mpos": "motor side", "jpos": "joint encoder", "pos": "position"}[signal],
            "joint_metrics": joint_metrics,
            "hints": tuning_hints(metrics, kind),
            "gains": gains,
            "time": time.time(),
        }
        await self._broadcast("robot.step_result", result)
        return result

    # ------------------------------------------------------- calibration (v7.1)
    async def test_direction(self, joint: Any, amount: Any = None, duty: Any = None) -> Dict[str, Any]:
        """Short open-loop move of an ESP32-driven motor; the board answers when it has finished."""
        index = self._joint_index(joint)
        if not self.supports("calib"):
            raise DeviceRequestError("old_library", "Update the board to DCLabRobot 0.3.1 or newer for the calibration wizard.")
        fields: Dict[str, Any] = {"j": index}
        if amount is not None:
            try:
                number = float(amount)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", "amount must be a number")
            if not (math.isfinite(number) and 0 < abs(number) <= 6.3):
                raise DeviceRequestError("bad_value", "travel must be between 0 and 6.3 motor rad")
            fields["amt"] = abs(number)
        if duty is not None:
            try:
                number = float(duty)
            except (TypeError, ValueError):
                raise DeviceRequestError("bad_value", "duty must be a number")
            if not (math.isfinite(number) and 0 < abs(number) <= 0.8):
                raise DeviceRequestError("bad_value", "duty must be between 0 and 0.8")
            fields["duty"] = abs(number)
        reply = await self.request("TEST_DIR", timeout=4.0, **fields)
        return {
            "joint": index,
            "driver": reply.get("drv"),
            "commanded": reply.get("cmd"),
            "motor_encoder": reply.get("menc"),
            "joint_encoder": reply.get("jenc"),
        }

    async def set_calibration(self, joint: Any, cal: Any, save: bool = False) -> Dict[str, Any]:
        """Apply (and optionally save) a joint calibration without restarting the board."""
        index = self._joint_index(joint)
        if not self.supports("calib"):
            raise DeviceRequestError("old_library", "Update the board to DCLabRobot 0.3.1 or newer for the calibration wizard.")
        if not isinstance(cal, dict) or not cal:
            raise DeviceRequestError("bad_value", "cal must be an object like {\"gear\": 5}")
        clean: Dict[str, Any] = {}
        for key, value in cal.items():
            if key in CAL_BOOLEANS:
                clean[key] = bool(value)
            elif key == "home" and value is None:
                clean[key] = False                    # the board clears the power-on pose
            elif key in CAL_NUMBERS:
                try:
                    number = float(value)
                except (TypeError, ValueError):
                    raise DeviceRequestError("bad_value", f"{key} must be a number")
                if not math.isfinite(number):
                    raise DeviceRequestError("bad_value", f"{key} must be a finite number")
                clean[key] = int(number) if key == "dir" else number
            else:
                raise DeviceRequestError("bad_value", f"unknown calibration value '{key}'")
        if "dir" in clean and clean["dir"] not in (1, -1):
            raise DeviceRequestError("bad_value", "dir must be 1 or -1")
        reply = await self.request("SET_CAL", timeout=2.5, j=index, c=clean, save=bool(save))
        try:
            await self.request("GET_CONFIG", timeout=2.0)
        except DeviceRequestError:
            pass
        return {
            "joint": index,
            "saved": bool(reply.get("saved")),
            "gear": reply.get("gear"),
            "dir": reply.get("dir"),
            "offset": reply.get("offset"),
            "ezero": reply.get("ezero"),
            "config": self.config,
        }

