"""
venv_bootstrap.py
─────────────────
Call `bootstrap()` at the top of any script that needs the package-local
venv (rlottie-python, luma.oled, Pillow).

It locates the venv using ament_index so no paths are hardcoded.
"""

import os
import sys


def bootstrap(package_name: str = "oled_animations") -> str:
    """
    Add the package-local venv site-packages to sys.path.
    Returns the path to the venv's Python interpreter.

    Safe to call multiple times (idempotent).
    """
    try:
        from ament_index_python.packages import get_package_prefix
    except ImportError:
        raise RuntimeError(
            "ament_index_python not found — are you inside a sourced ROS 2 workspace?"
        )

    prefix   = get_package_prefix(package_name)
    venv_dir = os.path.join(prefix, "lib", package_name, "venv")

    if not os.path.isdir(venv_dir):
        raise RuntimeError(
            f"venv not found at {venv_dir}\n"
            "Did you run  colcon build  after adding requirements.txt?"
        )

    # Locate site-packages (python3.x subfolder varies by platform)
    lib_dir = os.path.join(venv_dir, "lib")
    site_packages = None
    for entry in os.listdir(lib_dir):
        candidate = os.path.join(lib_dir, entry, "site-packages")
        if entry.startswith("python") and os.path.isdir(candidate):
            site_packages = candidate
            break

    if site_packages is None:
        raise RuntimeError(f"Could not find site-packages inside {venv_dir}")

    if site_packages not in sys.path:
        sys.path.insert(0, site_packages)

    return os.path.join(venv_dir, "bin", "python3")
