"""Run the checks against a target and build the report."""

from __future__ import annotations

import asyncio
import contextlib
import time
import traceback
from collections.abc import Callable, Sequence
from datetime import datetime
from pathlib import Path

from robotic_simulator import __version__
from robotic_simulator.conformance.checks import Check, Context, Level, checks_for
from robotic_simulator.conformance.report import CheckResult, DeviceSummary, Report, Summary
from robotic_simulator.conformance.targets import Device, MotionGuard, Target, Unavailable
from robotic_simulator.hardware.devices.client import DeviceClient, DeviceError, DeviceInfo

_HERE = Path(__file__).resolve().parent

NEEDS_HOOKS = (
    "needs the test hooks of a device program (--spawn or --fake); on a board, the bench "
    "tests cover it (docs/HARDWARE_TESTS.md)"
)
NEEDS_FRESH = "needs a device started with other options (--spawn or --fake)"
BETWEEN_CHECKS_S = 0.2
"""On a board (one device for the whole run), the pause before each check."""


class MotionNotAllowed(ValueError):
    """Level ``motion`` without ``allow_motion``: refused before connecting."""


async def run(
    target: Target,
    level: Level = "protocol",
    *,
    allow_motion: bool = False,
    only: Sequence[str] | None = None,
    on_result: Callable[[CheckResult], None] | None = None,
    on_device: Callable[[DeviceSummary], None] | None = None,
    sent: list[str] | None = None,
    encoding: str = "json0",
) -> Report:
    """Run every check of ``level`` (``motion`` includes ``protocol``) against ``target``.

    ``only``: these check ids alone. ``on_device`` is called once the device has
    answered, ``on_result`` after each check.
    ``sent`` collects the type of every message written, on every link.
    ``encoding``: ``json0`` (v0 JSON lines) or ``bin1`` (binary v1, ADR-0020): the
    device must accept ``SET_ENCODING`` to it on every link.
    """
    if not __debug__:
        raise RuntimeError("the checks are assert statements: run Python without -O")
    if level == "motion" and not allow_motion:
        raise MotionNotAllowed("level motion moves motors: it needs allow_motion (--allow-motion)")
    record = [] if sent is None else sent
    selected = checks_for(level)
    if only is not None:
        unknown = sorted(set(only) - {c.id for c in selected})
        if unknown:
            raise ValueError(f"no check {', '.join(unknown)} at level {level}")
        selected = [c for c in selected if c.id in only]
    started = datetime.now().astimezone().isoformat(timespec="seconds")
    t0 = time.monotonic()
    report = Report(
        tool=f"robotic-simulator {__version__}",
        started=started,
        seconds=0.0,
        target=target.describe() | ({"encoding": encoding} if encoding != "json0" else {}),
        level=level,
        allow_motion=allow_motion,
        device=None,
        checks=[],
        summary=Summary(passed=0, failed=0, skipped=0),
        ok=False,
    )

    fixed: Device | None = None
    try:
        device = await target.start()
        try:
            info = await _probe(device, allow_motion, record, encoding)
        finally:
            if target.spawns:
                await device.stop()
            else:
                fixed = device
    except (OSError, DeviceError, RuntimeError, TimeoutError) as exc:
        report.error = f"couldn't reach the device: {exc}"
        report.seconds = round(time.monotonic() - t0, 3)
        return report
    report.device = _summary(info)
    if on_device is not None:
        on_device(report.device)

    for c in selected:
        result = await _run_one(c, target, fixed, info, allow_motion, record, encoding)
        report.checks.append(result)
        if on_result is not None:
            on_result(result)

    counts = {r: sum(x.result == r for x in report.checks) for r in ("pass", "fail", "skip")}
    report.summary = Summary(passed=counts["pass"], failed=counts["fail"], skipped=counts["skip"])
    report.ok = counts["fail"] == 0
    report.seconds = round(time.monotonic() - t0, 3)
    return report


async def run_check(
    check: Check,
    target: Target,
    *,
    allow_motion: bool = True,
    sent: list[str] | None = None,
    encoding: str = "json0",
) -> CheckResult:
    """One check against ``target`` (a device program), probing it first. For the tests."""
    record = [] if sent is None else sent
    device = await target.start()
    try:
        info = await _probe(device, allow_motion, record, encoding)
    finally:
        await device.stop()
    return await _run_one(check, target, None, info, allow_motion, record, encoding)


async def _probe(
    device: Device, allow_motion: bool, sent: list[str], encoding: str = "json0"
) -> DeviceInfo:
    """HELLO and CAPABILITIES, for the report and for the checks to read; in bin1,
    the device must also accept ``SET_ENCODING bin1``."""
    client = DeviceClient(
        MotionGuard(await device.open(), allow_motion, sent), bin1=encoding == "bin1"
    )
    try:
        info = await client.connect()
        await client.negotiate_encoding()
        if client.encoding != encoding:
            raise DeviceError(
                f"the device doesn't switch to {encoding} "
                f"(its HELLO_ACK lists {', '.join(info.hello.encodings)})"
            )
        return info
    finally:
        await client.close()


async def _run_one(
    c: Check,
    target: Target,
    fixed: Device | None,
    info: DeviceInfo,
    allow_motion: bool,
    sent: list[str],
    encoding: str = "json0",
) -> CheckResult:
    def done(result: str, message: str | None, seconds: float = 0.0) -> CheckResult:
        return CheckResult(
            id=c.id,
            level=c.level,
            title=c.title,
            result=result,  # type: ignore[arg-type]
            seconds=round(seconds, 3),
            message=message,
        )

    if (c.hooks or c.fresh) and not target.spawns:
        return done("skip", NEEDS_HOOKS if c.hooks else NEEDS_FRESH)
    if info.hello.channels < c.min_channels:
        has = info.hello.channels
        return done("skip", f"needs {c.min_channels} channels; this device has {has}")

    if fixed is not None:
        # Give the board time to notice the last check's link closed: over TCP it
        # serves one client at a time and would answer a quick reconnect "# busy".
        await asyncio.sleep(BETWEEN_CHECKS_S)
    t0 = time.monotonic()
    device: Device | None = None
    ctx: Context | None = None
    try:
        device = fixed if fixed is not None else await target.start()
        ctx = Context(target, device, info, allow_motion, sent, encoding)
        # A board keeps its settings and positions from the last check.
        ctx.reset_channels = (
            fixed is not None
            and c.level == "motion"
            and c.id != "motion.set_zero"
            and "set_zero" in info.capabilities.features
        )
        ctx.settle = fixed is not None and c.level == "motion"
        await asyncio.wait_for(c.fn(ctx), c.timeout_s)
        return done("pass", None, time.monotonic() - t0)
    except Unavailable as exc:
        return done("skip", str(exc), time.monotonic() - t0)
    except AssertionError as exc:
        return done("fail", _explain(exc), time.monotonic() - t0)
    except TimeoutError as exc:
        took = time.monotonic() - t0
        if took >= c.timeout_s:
            return done("fail", f"the check took longer than {c.timeout_s:g} s", took)
        return done("fail", _explain(exc, "an answer didn't come in time"), took)
    except Exception as exc:  # a broken link, a bad reply: the check fails, the run goes on
        return done("fail", f"{type(exc).__name__}: {exc}", time.monotonic() - t0)
    finally:
        if ctx is not None:
            await ctx.close()
        if device is not None and fixed is None:
            with contextlib.suppress(Exception):
                await device.stop()


def _explain(exc: BaseException, default: str = "") -> str:
    """The message, and the line of the check that failed."""
    message = str(exc).strip() or default
    where = ""
    for frame in reversed(traceback.extract_tb(exc.__traceback__)):
        if Path(frame.filename).resolve().parent == _HERE:
            where = f"{(frame.line or '').strip()} ({Path(frame.filename).name}:{frame.lineno})"
            break
    if message and where:
        return f"{message} — at {where}"
    return message or where or "failed"


def _summary(info: DeviceInfo) -> DeviceSummary:
    hello = info.hello
    caps = info.capabilities.model_dump(
        mode="json", exclude={"v", "s", "re", "t", "more"}, exclude_none=True
    )
    return DeviceSummary(
        device=hello.device,
        board=hello.board,
        fw=hello.fw,
        uid=hello.uid,
        protocol=hello.protocol,
        channels=hello.channels,
        encodings=list(hello.encodings),
        capabilities=caps,
    )


__all__ = ["MotionNotAllowed", "run", "run_check"]
