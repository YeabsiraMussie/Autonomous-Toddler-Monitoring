#!/usr/bin/env python3
"""Run the vendor simulation gait node without its privileged scheduling call."""
import os
import runpy

import roslib.packages
from jethexa_controller import config, jethexa


class SimulationOS:
    """Replace only the gait module's OS reference."""

    getpid = staticmethod(os.getpid)

    @staticmethod
    def system(command):
        expected = "sudo renice -n -19 -p {}".format(os.getpid())
        if command != expected:
            raise RuntimeError("Unexpected vendor shell command")
        print("Simulation gait: skipping privileged renice", flush=True)
        return 0


if __name__ == "__main__":
    if config.SIMULATE is not True:
        raise SystemExit("Vendor SIMULATE must be True")
    jethexa.os = SimulationOS()
    scripts = roslib.packages.find_node("jethexa_controller", "jethexa_controller_main.py")
    runpy.run_path(scripts[0], run_name="__main__")
