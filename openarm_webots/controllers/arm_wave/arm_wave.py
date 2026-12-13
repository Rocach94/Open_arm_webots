"""Raise both OpenArm hands and wave with the wrists and gripper fingers."""

import math

from controller import Robot


def smooth_start(value: float) -> float:
    value = max(0.0, min(1.0, value))
    return value * value * (3.0 - 2.0 * value)


robot = Robot()
time_step = int(robot.getBasicTimeStep())
sides = ("left", "right")
motors = {
    side: {
        joint: robot.getDevice(f"openarm_{side}_{joint}")
        for joint in ("joint1", "joint2", "joint4", "joint5", "joint6",
                      "finger_joint1", "finger_joint2")
    }
    for side in sides
}
sensors = {
    side: {
        joint: robot.getDevice(f"openarm_{side}_{joint}_sensor")
        for joint in ("joint2", "joint6")
    }
    for side in sides
}

for side in sides:
    for sensor in sensors[side].values():
        sensor.enable(time_step)
    motors[side]["joint1"].setVelocity(1.0)
    motors[side]["joint2"].setVelocity(1.2)
    motors[side]["joint4"].setVelocity(1.2)
    motors[side]["joint5"].setVelocity(2.0)
    motors[side]["joint6"].setVelocity(2.5)
    motors[side]["finger_joint1"].setVelocity(1.0)
    motors[side]["finger_joint2"].setVelocity(1.0)

next_report = 0.0
while robot.step(time_step) != -1:
    t = robot.getTime()
    raised = smooth_start(t / 3.0)
    waving = smooth_start((t - 2.5) / 0.8)
    phase = 2.0 * math.pi * 0.8 * (t - 3.0)

    for side in sides:
        mirror = -1.0 if side == "left" else 1.0
        # Joint 2 lifts the arm out from the body. The opposing target signs
        # follow the mirrored joint limits in the OpenArm PROTO.
        motors[side]["joint1"].setPosition(mirror * 0.12 * raised)
        motors[side]["joint2"].setPosition(mirror * 2.1 * raised)
        motors[side]["joint4"].setPosition(0.35 * raised)
        # Flex and twist the wrist while opening and closing the fingers.
        wrist = waving * math.sin(phase + (0.35 if side == "right" else 0.0))
        motors[side]["joint5"].setPosition(mirror * 0.25 * wrist)
        motors[side]["joint6"].setPosition(0.48 * wrist)
        finger = -mirror * raised * (0.32 + 0.16 * waving * math.sin(phase))
        motors[side]["finger_joint1"].setPosition(finger)
        motors[side]["finger_joint2"].setPosition(finger)

    if t >= next_report:
        print(
            f"t={t:.2f}s, shoulder2="
            + ", ".join(f"{sensors[side]['joint2'].getValue():.3f}" for side in sides)
            + ", wrist6="
            + ", ".join(f"{sensors[side]['joint6'].getValue():.3f}" for side in sides),
            flush=True,
        )
        next_report += 2.0
