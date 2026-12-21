"""
Compatibility wrapper for LQR gain generation.

Delegates directly to generate_control_params.py so all physical parameters and
LQR cubic polynomial coefficients remain synchronized with export_data.json & slr_robot.xml.
"""

from __future__ import annotations

import sys

from generate_control_params import main

if __name__ == "__main__":
    sys.exit(main())
