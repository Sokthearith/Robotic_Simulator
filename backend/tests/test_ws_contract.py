"""Contract test, Python side: every WebSocket message type round-trips
through the pydantic models. The TypeScript side reads the same examples
(frontend/tests/unit/wsContract.test.ts)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from pydantic import ValidationError

from robotic_simulator.api import schemas as s


def _examples(name: str) -> dict:
    return json.loads((Path(__file__).parent / "contract" / name).read_text(encoding="utf-8"))


# ws_examples.p5.json and ws_examples.p7.json add Phase 5's and Phase 7's
# messages (their own files so the TypeScript halves can be owned by different
# tasks; together they cover every type).
FILES = ("ws_examples.json", "ws_examples.p5.json", "ws_examples.p7.json")
EXAMPLES = {
    side: [ex for name in FILES for ex in _examples(name)[side]] for side in ("client", "server")
}
ADAPTERS = {"client": s.client_message_adapter, "server": s.server_message_adapter}
TYPES = {"client": s.CLIENT_MESSAGE_TYPES, "server": s.SERVER_MESSAGE_TYPES}
CASES = [
    pytest.param(side, ex, id=f"{side}:{ex['type']}:{i}")
    for side in ("client", "server")
    for i, ex in enumerate(EXAMPLES[side])
]


@pytest.mark.parametrize("side", ["client", "server"])
def test_every_message_type_has_an_example(side: str) -> None:
    assert {ex["type"] for ex in EXAMPLES[side]} == set(TYPES[side])


@pytest.mark.parametrize(("side", "example"), CASES)
def test_example_round_trips(side: str, example: dict) -> None:
    model = ADAPTERS[side].validate_python(example)
    assert model.model_dump(mode="json", exclude_unset=True) == example
    # What the server actually sends (optional fields left out when empty).
    assert ADAPTERS[side].validate_python(s.dump(model)) == model


@pytest.mark.parametrize(("side", "example"), CASES)
def test_unknown_fields_are_rejected(side: str, example: dict) -> None:
    with pytest.raises(ValidationError):
        ADAPTERS[side].validate_python({**example, "unexpected": 1})


@pytest.mark.parametrize(("side", "example"), CASES)
def test_required_fields_are_required(side: str, example: dict) -> None:
    model = ADAPTERS[side].validate_python(example)
    required = [
        name
        for name, field in type(model).model_fields.items()
        if field.is_required() and name in example
    ]
    for name in required:
        partial = {k: v for k, v in example.items() if k != name}
        with pytest.raises(ValidationError):
            ADAPTERS[side].validate_python(partial)
