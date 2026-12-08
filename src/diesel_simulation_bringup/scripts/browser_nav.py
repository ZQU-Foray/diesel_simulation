#!/usr/bin/env python3
"""Attach the web node to an existing simulation using the bringup profiles."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diesel_simulation_web.browser_nav import main

if __name__ == "__main__":
    package = "diesel_simulation_bringup"
    main(
        profile_share=get_package_share_directory(package),
        accept_executable=Path(get_package_prefix(package))
        / "lib"
        / package
        / "accept.py",
    )
