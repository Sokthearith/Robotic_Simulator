"""``robotic-simulator`` command: start the local server and open the browser.

``robotic-simulator conformance …`` runs the device conformance tool instead
(``robotic_simulator.conformance.cli``).
"""

from __future__ import annotations

import argparse
import os
import socket
import sys
import threading
import webbrowser

import uvicorn

REPORT_ENV = "ROBOTIC_SIMULATOR_REPORT"
# Read by robotic_simulator.model.catalog; set here so --reload workers see it too.
ROBOTS_ENV = "ROBOTIC_SIMULATOR_ROBOTS"


def app_factory():  # noqa: ANN201 - imported by uvicorn as a factory
    """Entry point for uvicorn (also with ``--reload``, which re-imports it)."""
    from robotic_simulator.api.app import create_app

    return create_app(report_path=os.environ.get(REPORT_ENV) or None)


def find_free_port(host: str, start: int, tries: int = 10) -> int | None:
    """Like v4: use the first free port in ``start .. start + tries - 1``."""
    for port in range(start, start + tries):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            # Same rule as v4 and uvicorn: SO_REUSEADDR lets us reuse a port whose
            # old connections are in TIME_WAIT. On Windows it would let two servers
            # share a busy port, so it is only set elsewhere.
            if os.name != "nt":
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind((host, port))
            except OSError:
                continue
            return port
    return None


def main(argv: list[str] | None = None) -> None:
    args_list = sys.argv[1:] if argv is None else argv
    if args_list[:1] == ["conformance"]:  # the device conformance tool (docs/CONFORMANCE.md)
        from robotic_simulator.conformance.cli import main as conformance

        sys.exit(conformance(args_list[1:]))
    parser = argparse.ArgumentParser(
        prog="robotic-simulator",
        description="Robotic Simulator local server",
        epilog="robotic-simulator conformance --help: check a device against protocol v0",
    )
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="bind address (default 127.0.0.1: the server will control hardware)",
    )
    parser.add_argument("--no-browser", action="store_true", help="don't open a browser tab")
    parser.add_argument("--reload", action="store_true", help="restart on code changes (dev)")
    parser.add_argument(
        "--report", default=None, help="write the browser self-test report to this JSON file"
    )
    parser.add_argument(
        "--robots-dir", default=None, help="folder with the robot files (default: robots/)"
    )
    args = parser.parse_args(args_list)

    port = find_free_port(args.host, args.port)
    if port is None:
        print(f"[!] No free port in {args.port}..{args.port + 9}")
        sys.exit(1)
    if port != args.port:
        print(f"[!] Port {args.port} is busy; using {port}. The Vite dev server expects 8000.")
    if args.report:
        os.environ[REPORT_ENV] = os.path.abspath(args.report)
    if args.robots_dir:
        os.environ[ROBOTS_ENV] = os.path.abspath(args.robots_dir)

    url = f"http://localhost:{port}"
    print("\n" + "=" * 70)
    print(" ROBOTIC SIMULATOR")
    print("=" * 70)
    print(f" [✓] Server running at:           {url}")
    print(f" [✓] Geometry self-test at:       {url}/?selftest=1")
    print(" Press Ctrl+C to stop.\n", flush=True)

    if not args.no_browser:
        threading.Timer(1.0, webbrowser.open, args=(url,)).start()

    uvicorn.run(
        "robotic_simulator.cli:app_factory",
        factory=True,
        host=args.host,
        port=port,
        reload=args.reload,
        log_level="warning",
    )


if __name__ == "__main__":
    main()
