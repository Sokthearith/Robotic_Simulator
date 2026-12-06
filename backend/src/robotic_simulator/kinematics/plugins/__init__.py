"""IK solver plugins, selected with ``ik.solver: <name>`` in a robot file.

A plugin is a module here that defines a class following
``robotic_simulator.kinematics.ik.IkSolver`` and calls ``register_solver``
with an instance on import. Add the module to the import list below.

A plugin should check the structure it expects in ``check`` and explain any
mismatch in plain words, because robot files are written by people.
"""

from robotic_simulator.kinematics.plugins import scara_analytic

__all__ = ["scara_analytic"]
