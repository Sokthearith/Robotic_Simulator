"""Shared pytest set-up for the backend tests."""

from __future__ import annotations

from pathlib import Path

import pytest

from robotic_simulator.model.catalog import HOME_ENV


@pytest.fixture(autouse=True)
def _private_user_folder(
    tmp_path_factory: pytest.TempPathFactory, monkeypatch: pytest.MonkeyPatch
) -> Path:
    """Every test gets an empty user data folder (P6-T6, ADR-0019), so robots the
    owner saved in ``~/.robotic_simulator`` never change a test's result, and no
    test writes there."""
    home = tmp_path_factory.mktemp("robotic_simulator_home")
    monkeypatch.setenv(HOME_ENV, str(home))
    return home
