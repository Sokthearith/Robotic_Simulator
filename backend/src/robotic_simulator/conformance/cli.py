"""``robotic-simulator conformance``: run the device checks against a device.

    robotic-simulator conformance (--serial PORT | --tcp HOST[:PORT] | --spawn CMD | --fake)
        [--level protocol|motion] [--allow-motion] [--encoding json0|bin1] [--json REPORT]

Exit code 0 only if the device answered and no check failed (a skipped check
doesn't fail the run), 1 otherwise, 2 for a usage error. Level ``motion``
without ``--allow-motion`` is a usage error, before anything is opened.
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import sys
from pathlib import Path
from typing import TextIO

from robotic_simulator.conformance.checks import CHECKS, LEVELS
from robotic_simulator.conformance.report import CheckResult, DeviceSummary, Report
from robotic_simulator.conformance.runner import run
from robotic_simulator.conformance.targets import (
    SerialTarget,
    SpawnTarget,
    Target,
    TcpTarget,
    parse_tcp_address,
)
from robotic_simulator.hardware.protocol.bin1 import ENCODINGS
from robotic_simulator.hardware.transports import DEFAULT_BAUD

BENCH_CHECKLIST = """\
Level motion ENABLES and MOVES the motors. Before you go on (SAFETY.md §3):
  1. The motor is disconnected from the mechanism (or has a flag on the shaft),
     and the driver's current limit is set low.
  2. You can reach the E-stop, and it cuts the motor power.
  3. Nothing and nobody is near the moving parts.
The checks configure each channel with fast test limits (±3 rad, 8 rad/s), so
expect up to three turns either way. Press Ctrl-C to stop at any time.
"""

_MARK = {"pass": "PASS", "fail": "FAIL", "skip": "skip"}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="robotic-simulator conformance",
        description="Check that a device speaks protocol v0 right (docs/CONFORMANCE.md). "
        "By default (level protocol) nothing is enabled or moved.",
    )
    where = parser.add_mutually_exclusive_group()
    where.add_argument("--serial", metavar="PORT", help="a board on this serial port")
    where.add_argument(
        "--tcp", metavar="HOST[:PORT]", help="a board on the network (port 5757 by default)"
    )
    where.add_argument(
        "--spawn",
        metavar="CMD",
        help="a device program with FakeDevice's command line, e.g. "
        "firmware/.pio/build/native_device/program; a fresh copy for every check",
    )
    where.add_argument("--fake", action="store_true", help="FakeDevice, the Python reference")
    parser.add_argument(
        "--baud", type=int, default=DEFAULT_BAUD, help=f"with --serial (default {DEFAULT_BAUD})"
    )
    parser.add_argument(
        "--link",
        choices=["pty", "tcp"],
        default=None,
        help="with --spawn or --fake: serve on a pseudo-terminal or on TCP "
        "(default pty; tcp on Windows)",
    )
    parser.add_argument(
        "--level",
        choices=LEVELS,
        default="protocol",
        help="protocol (default: nothing moves) or motion (also enables and moves the motors)",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="needed for --level motion: you have done the bench checklist of SAFETY.md §3",
    )
    parser.add_argument(
        "--encoding",
        choices=ENCODINGS,
        default="json0",
        help="json0 (default: v0 JSON lines) or bin1 (binary protocol v1: the device must "
        "accept SET_ENCODING bin1 on every link)",
    )
    parser.add_argument("--json", metavar="REPORT", help="write the report to this JSON file")
    parser.add_argument(
        "--check", metavar="ID", action="append", help="run only this check (repeatable)"
    )
    parser.add_argument("--list", action="store_true", help="list the checks and exit")
    parser.add_argument("-v", "--verbose", action="store_true", help="show the device's faults")
    return parser


def target_from(args: argparse.Namespace, parser: argparse.ArgumentParser) -> Target:
    if args.link is not None and not (args.spawn or args.fake):
        parser.error("--link goes with --spawn or --fake")
    link = args.link or ("tcp" if sys.platform == "win32" else "pty")
    if args.serial:
        return SerialTarget(args.serial, args.baud)
    if args.tcp:
        try:
            return TcpTarget(*parse_tcp_address(args.tcp))
        except ValueError as exc:
            parser.error(f"argument --tcp: {exc}")
    if args.spawn:
        try:
            return SpawnTarget.command(args.spawn, link)
        except ValueError as exc:
            parser.error(f"argument --spawn: {exc}")
    if args.fake:
        return SpawnTarget.fake(link)
    parser.error("one of the arguments --serial --tcp --spawn --fake is required")


def print_checks(out: TextIO) -> None:
    for c in CHECKS:
        needs = [n for n, on in (("hooks", c.hooks), ("program", c.fresh)) if on]
        extra = f" [needs {', '.join(needs)}]" if needs else ""
        out.write(f"{c.level:<9} {c.id:<28} {c.title}{extra}\n")


def print_result(out: TextIO, result: CheckResult) -> None:
    out.write(f"  {_MARK[result.result]}  {result.id:<28} {result.seconds:6.2f} s\n")
    if result.message:
        out.write(f"        {result.message}\n")
    out.flush()


def print_device(out: TextIO, d: DeviceSummary) -> None:
    out.write(
        f"Device: {d.device} on {d.board}, firmware {d.fw}, uid {d.uid}, "
        f"{d.channels} channel{'s' if d.channels != 1 else ''}\n"
    )
    out.flush()


def print_summary(out: TextIO, report: Report) -> None:
    s = report.summary
    verdict = "PASSED" if report.ok else "FAILED"
    out.write(
        f"\n{verdict}: {s.passed} passed, {s.failed} failed, {s.skipped} skipped "
        f"at level {report.level} in {report.seconds:.1f} s\n"
    )


def main(argv: list[str] | None = None, out: TextIO | None = None) -> int:
    out = out or sys.stdout
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.list:
        print_checks(out)
        return 0
    if args.level == "motion" and not args.allow_motion:
        parser.error(
            "--level motion enables and moves the motors: add --allow-motion once you have "
            "done the bench checklist of SAFETY.md §3"
        )
    target = target_from(args, parser)
    if not args.verbose:  # the faults the checks cause on purpose aren't news
        logging.getLogger("robotic_simulator.hardware").setLevel(logging.ERROR)
    if args.level == "motion":
        out.write(BENCH_CHECKLIST + "\n")
    elif args.allow_motion:
        out.write("note: --allow-motion has no effect at level protocol: nothing moves\n")

    described = ", ".join(f"{k}={v}" for k, v in target.describe().items())
    out.write(
        f"Conformance checks, level {args.level}, encoding {args.encoding}, against {described}\n"
    )
    out.flush()
    try:
        report = asyncio.run(
            run(
                target,
                args.level,
                allow_motion=args.allow_motion,
                only=args.check,
                on_result=lambda r: print_result(out, r),
                on_device=lambda d: print_device(out, d),
                encoding=args.encoding,
            )
        )
    except ValueError as exc:  # an unknown --check
        parser.error(str(exc))
    except KeyboardInterrupt:
        out.write("\nstopped\n")
        return 130
    if report.error:
        out.write(f"error: {report.error}\n")
    else:
        print_summary(out, report)
    if args.json:
        Path(args.json).write_text(report.model_dump_json(indent=2) + "\n", encoding="utf-8")
        out.write(f"Report: {args.json}\n")
    return 0 if report.ok else 1


if __name__ == "__main__":
    sys.exit(main())
