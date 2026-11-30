"""Dependency-friendly launcher for the bundled ``modsim-robotics-studio`` command."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from modsim_robotics import __version__
from modsim_robotics.user_data import UserDataError, resolve_studio_target


def cli() -> None:
    """Launch the Studio project landing page or open an existing saved project.

    Raises:
        SystemExit: With the application exit status, or status 2 for invalid
            options, a target that is not a project, or missing Studio dependencies.
    """
    parser = argparse.ArgumentParser(
        prog="modsim-robotics-studio",
        description="Create or open a Studio project.",
    )
    parser.add_argument(
        "project_path",
        nargs="?",
        metavar="PROJECT",
        help="Saved project manifest/directory; omit to show the project landing page.",
    )
    parser.add_argument("--pack", help=argparse.SUPPRESS)
    parser.add_argument("--project", type=Path, help="Open a project manifest or directory.")
    parser.add_argument(
        "--home",
        type=Path,
        help="ModSim home; defaults to MODSIM_PATH, legacy MODSIM_HOME, then ~/.modsim_robotics.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    arguments = parser.parse_args()
    if (
        sum(
            value is not None
            for value in (
                arguments.project_path,
                arguments.pack,
                arguments.project,
            )
        )
        > 1
    ):
        parser.error(
            "Pass one positional path, --pack, or --project, not both or multiple selections."
        )
    if arguments.pack is not None:
        parser.error(
            "Studio requires a project. Start Studio to create or open a project, "
            "then import or choose the Robot Pack within that project. "
            "Use --project PATH to open a saved project."
        )
    selector = arguments.project
    if selector is None:
        selector = arguments.project_path
    try:
        initial_path = (
            resolve_studio_target(selector, home=arguments.home) if selector is not None else None
        )
    except UserDataError as error:
        parser.error(str(error))

    try:
        from modsim_robotics_studio.app import main
    except ImportError as error:
        print(
            "ModSim Studio dependencies are not installed. "
            "Install with: pip install modsim-robotics",
            file=sys.stderr,
        )
        raise SystemExit(2) from error
    raise SystemExit(main(initial_path, home=arguments.home))
