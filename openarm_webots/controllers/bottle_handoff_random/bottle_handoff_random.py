"""Choose the first style in the randomized bottle handoff world."""

from pathlib import Path
import sys

from controller import Supervisor

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from style_cycle import start_first_episode


robot = Supervisor()
start_first_episode(robot)
# Flush the field changes to Webots; changing Robot.controller restarts us.
while robot.step(int(robot.getBasicTimeStep())) != -1:
    pass
