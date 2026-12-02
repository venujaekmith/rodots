"""eLLo Stack-Anchored 4-Way Cardinal Topological Maze Solver: Webots entry point.

All logic lives in the `ello/` package (see IMPLEMENTATION_DETAILS.md). This file only starts it.
"""

import sys

from controller import Robot

from ello.app import ElloController


def main():
    try:
        ElloController(Robot()).run()
    except RuntimeError as exc:
        print(f"CONTROLLER ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
