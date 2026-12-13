"""Sweep both OpenArm shoulders gently to check the imported Webots motors."""

import math

from controller import Robot


robot = Robot()
time_step = int(robot.getBasicTimeStep())
motors = [robot.getDevice(f"openarm_{side}_joint1") for side in ("left", "right")]
sensors = [robot.getDevice(f"openarm_{side}_joint1_sensor") for side in ("left", "right")]

for sensor in sensors:
    sensor.enable(time_step)

next_report = 0.0
while robot.step(time_step) != -1:
    target = 0.2 * math.sin(robot.getTime())
    for motor, direction in zip(motors, (1, -1)):
        motor.setPosition(direction * target)
    if robot.getTime() >= next_report:
        print(
            f"t={robot.getTime():.2f}s, shoulders="
            + ", ".join(f"{sensor.getValue():.3f}" for sensor in sensors),
            flush=True,
        )
        next_report += 2.0
