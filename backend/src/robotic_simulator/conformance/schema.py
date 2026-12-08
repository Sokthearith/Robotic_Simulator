"""Print the conformance report's JSON schema (``docs/schema/conformance-report-0.1.json``).

python -m robotic_simulator.conformance.schema > docs/schema/conformance-report-0.1.json
"""

import sys

from robotic_simulator.conformance.report import json_schema_text

if __name__ == "__main__":
    sys.stdout.write(json_schema_text())
