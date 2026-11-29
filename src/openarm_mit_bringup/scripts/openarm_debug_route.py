#!/usr/bin/python3
"""Switch both JTCs together during calibration or direct MIT debugging."""

from openarm_mit_bringup.openarm_mode import run_cli, switch_debug_route

if __name__ == "__main__":
    run_cli("openarm_debug_route", ("direct", "chained"), switch_debug_route)
