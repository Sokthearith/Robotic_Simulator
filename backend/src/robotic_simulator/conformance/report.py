"""The conformance report: what was tested, on which device, and each check's result.

``--json REPORT`` writes a ``Report``. Its JSON schema,
``docs/schema/conformance-report-0.1.json``, is generated from these models::

    python -m robotic_simulator.conformance.schema > docs/schema/conformance-report-0.1.json

and a test keeps the committed file in step with them.
"""

from __future__ import annotations

import json
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field

SCHEMA_FILE = "conformance-report-0.1.json"
REPORT_FORMAT = "robosim-conformance-report"
REPORT_VERSION = "0.1"

Result = Literal["pass", "fail", "skip"]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid")


class CheckResult(_Strict):
    id: str = Field(description="The check's id, e.g. 'watchdog.silence'")
    level: Literal["protocol", "motion"]
    title: str = Field(description="What the device must do, in plain words")
    result: Result
    seconds: float = Field(ge=0, description="How long the check took")
    message: str | None = Field(
        default=None, description="Why it failed or was skipped; null when it passed"
    )


class DeviceSummary(_Strict):
    """What the device said in HELLO_ACK and CAPABILITIES (DEVICE_PROTOCOL.md §3)."""

    device: str
    board: str
    fw: str
    uid: str
    protocol: int
    channels: int = Field(ge=0)
    encodings: list[str]
    capabilities: dict[str, Any] = Field(
        description="The merged CAPABILITIES: channels, watchdog_ms, max_telemetry_hz, features"
    )


class Summary(_Strict):
    passed: int = Field(ge=0)
    failed: int = Field(ge=0)
    skipped: int = Field(ge=0)


class Report(_Strict):
    format: Literal["robosim-conformance-report"] = REPORT_FORMAT
    version: Literal["0.1"] = REPORT_VERSION
    tool: str = Field(description="robotic-simulator and its version")
    started: str = Field(description="When the run started, ISO 8601 with the UTC offset")
    seconds: float = Field(ge=0)
    target: dict[str, Any] = Field(
        description="How the device was reached: {kind: serial|tcp|spawn|fake, …}"
    )
    level: Literal["protocol", "motion"]
    allow_motion: bool
    device: DeviceSummary | None = Field(
        description="null when the device couldn't be reached or didn't answer HELLO"
    )
    error: str | None = Field(
        default=None, description="Why the run couldn't start (no device), else null"
    )
    checks: list[CheckResult]
    summary: Summary
    ok: bool = Field(description="True only if the device answered and no check failed")


def json_schema() -> dict[str, Any]:
    schema = Report.model_json_schema()
    return {
        **schema,
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": f"https://github.com/Sokthearith/Robotic_Simulator/docs/schema/{SCHEMA_FILE}",
        "title": "Conformance report 0.1",
        "description": "What `robotic-simulator conformance --json` writes."
        " See docs/CONFORMANCE.md.",
    }


def json_schema_text() -> str:
    return json.dumps(json_schema(), indent=2) + "\n"
