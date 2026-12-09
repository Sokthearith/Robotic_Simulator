"""
DC_LAB Robotic Studio - entry point.

    python dc_lab_studio.py                 # opens http://localhost:8000
    python dc_lab_studio.py --port 8080
    python dc_lab_studio.py --no-browser
    python dc_lab_studio.py --page sim2     # opens Simulation 2.0 (also: builder, hardware, lab, calibrate)
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from backend.server import run  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description="DC_LAB Robotic Studio")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--page", default="", choices=["", "start", "hardware", "lab", "calibrate", "sim2", "builder"],
                        help="page to open in the browser")
    args = parser.parse_args()
    run(args.host, args.port, not args.no_browser, args.page)


if __name__ == "__main__":
    main()
