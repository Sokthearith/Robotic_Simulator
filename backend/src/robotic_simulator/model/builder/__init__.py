"""The robot builder's backend (Phase 7, ADR-0023): its catalog, the parts it
generates for a draft, its templates and the v7.4 import.

- ``catalog``: templates, modules, tools, bases, mounts and styles (data);
- ``generate``: a builder draft -> a complete ``robot-description/0.2`` file
  with ``part`` visuals, fitted ``capsule`` collisions and design notes;
- ``v74``: a v7.4 builder JSON file (mm, degrees) -> a builder draft.
"""

from robotic_simulator.model.builder.catalog import catalog_json
from robotic_simulator.model.builder.generate import (
    BuilderError,
    Note,
    arm_joints,
    from_rows,
    generate,
    generated_names,
    template_draft,
)

__all__ = [
    "BuilderError",
    "Note",
    "arm_joints",
    "catalog_json",
    "from_rows",
    "generate",
    "generated_names",
    "template_draft",
]
