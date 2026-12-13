"""Right body pickup, 90-degree handoff, and upright left-hand placement.

IK aims the gripper tips at scene objects. Gripper contact and friction move
the dynamic bottle during each attempt. The supervisor places it at a new
reachable location between attempts.
"""

from pathlib import Path
import sys
import math
import random
from types import SimpleNamespace

from controller import Supervisor

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from camera_setup import enable_cameras
from style_cycle import announce_style, start_next_episode

from kinematics import ArmChain, axis_angle, multiply, rotate


def mix(first, second, amount):
    amount = max(0.0, min(1.0, amount))
    blend = amount * amount * (3.0 - 2.0 * amount)
    return {name: first[name] + blend * (second[name] - first[name]) for name in first}


def elapsed(t, start, end):
    return (t - start) / (end - start)


robot = Supervisor()
step_ms = int(robot.getBasicTimeStep())
style_prefix = announce_style(robot, "bottle_handoff_90")
cameras = enable_cameras(robot, step_ms)
robot_node = robot.getSelf()
bottle = robot.getFromDef("BOTTLE")
crate = robot.getFromDef("CRATE")
if bottle is None or crate is None:
    raise RuntimeError("The world needs DEF BOTTLE and DEF CRATE")
crate_field = crate.getField("translation")
crate_size_field = crate.getField("size")
crate_rotation_field = crate.getField("rotation")
bottle_translation_field = bottle.getField("translation")
bottle_rotation_field = bottle.getField("rotation")
platform = robot.getFromDef("BOTTLE_START_PLATFORM")
if platform is None:
    raise RuntimeError("The world needs DEF BOTTLE_START_PLATFORM")
platform_position = tuple(platform.getField("translation").getSFVec3f())
platform_top = platform_position[2] + 0.005
start_bottle = tuple(bottle.getPosition())
pickup_center = start_bottle
crate_position = tuple(crate_field.getSFVec3f())
crate_size = tuple(crate_size_field.getSFVec3f())
crate_rotation = tuple(crate_rotation_field.getSFRotation())
rotation = robot_node.getField("rotation").getSFRotation()
if abs(rotation[0]) > 0.02 or abs(rotation[1]) > 0.02:
    raise RuntimeError(f"The robot root must rotate around world Z: {rotation}")
root_yaw = rotation[2] * rotation[3]
urdf = Path(__file__).resolve().parents[2] / "openarm_v2_webots.urdf"
chains = {side: ArmChain(urdf, side, root_yaw) for side in ("left", "right")}
motors = {}
sensors = {}
fingers = {}
finger_sensors = {}
for side, chain in chains.items():
    motors[side] = {name: robot.getDevice(name) for name in chain.motor_names}
    sensors[side] = {name: robot.getDevice(f"{name}_sensor") for name in chain.motor_names}
    for name in chain.motor_names:
        sensors[side][name].enable(step_ms)
        motors[side][name].setVelocity(4.0)
    fingers[side] = [robot.getDevice(f"openarm_{side}_finger_joint{i}") for i in (1, 2)]
    finger_sensors[side] = [robot.getDevice(f"openarm_{side}_finger_joint{i}_sensor") for i in (1, 2)]
    for motor in fingers[side]:
        motor.setVelocity(1.0)
    for sensor in finger_sensors[side]:
        sensor.enable(step_ms)


def command(side, positions, opening):
    for name, motor in motors[side].items():
        motor.setPosition(positions[name])
    # Positive finger positions open the left gripper; negative open the right.
    finger_target = opening if side == "left" else -opening
    for motor in fingers[side]:
        motor.setPosition(finger_target)


def measured_tcp(side):
    return measured_pose(side)[0]


def measured_pose(side):
    measured = {name: sensor.getValue() for name, sensor in sensors[side].items()}
    return chains[side].pose(measured)


def transpose(matrix):
    return tuple(tuple(matrix[j][i] for j in range(3)) for i in range(3))


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def subtract(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def target(side, position, seed, orientation=None, tolerance=0.025):
    solution, error = chains[side].inverse(
        position, seed, max_iterations=300 if orientation is not None else 120,
        orientation=orientation)
    if error > tolerance:
        raise RuntimeError(f"{side} IK target {position} is unreachable ({error:.3f} m)")
    return solution


home = {side: {name: 0.0 for name in chain.motor_names} for side, chain in chains.items()}
crate_top = crate_position[2] + crate_size[2]
placed_bottle = (crate_position[0], crate_position[1], crate_top + 0.04)
above_bottle = (crate_position[0], crate_position[1], crate_top + 0.06)


def build_plan(start):
    """Accept a starting pose only if every pickup and handoff IK target works."""
    grasp = add(start, (0.0, 0.0, 0.09))
    above = add(grasp, (0.0, 0.0, 0.27))
    lift = add(grasp, (0.0, 0.0, 0.20))
    handoff_height = max(start[2] + 0.34, crate_top + 0.27)
    right_handoff = (0.0, start[1], handoff_height)
    left_handoff = (-0.065, start[1] + 0.03, handoff_height)
    right_clear = target("right", (grasp[0], 0.1, 0.45), home["right"])
    right_high = target("right", (grasp[0], 0.20, above[2]), right_clear)
    right_above = target("right", above, right_high)
    right_grasp = target("right", grasp, right_above)
    grasp_rotation = chains["right"].pose(right_grasp)[1]
    right_lift = target("right", lift, right_grasp, grasp_rotation)
    handoff_tilt = axis_angle((0.0, 1.0, 0.0), math.radians(90.0))
    right_pass = target("right", right_handoff, right_lift,
                        multiply(handoff_tilt, grasp_rotation), tolerance=0.04)
    pass_rotation = chains["right"].pose(right_pass)[1]
    right_retreat_back = target(
        "right", add(right_handoff, (0.0, -0.10, 0.0)), right_pass,
        pass_rotation)
    right_retreat = target(
        "right", add(right_handoff, (0.0, -0.10, 0.07)),
        right_retreat_back, pass_rotation)
    left_raise = target("left", (-0.15, 0.0, 0.30), home["left"])
    left_clear = target("left", (-0.15, 0.08, 0.40), left_raise)
    left_high = target("left", (-0.15, 0.20, 0.50), left_clear)
    left_normal_pass = target("left", left_handoff, left_high)
    left_upright_rotation = chains["left"].pose(left_normal_pass)[1]
    left_tilt_rotation = multiply(handoff_tilt, left_upright_rotation)
    left_pass = target("left", left_handoff, left_normal_pass, left_tilt_rotation)
    return SimpleNamespace(right_clear=right_clear, right_high=right_high,
                           right_above=right_above, right_grasp=right_grasp,
                           right_lift=right_lift, right_pass=right_pass,
                           right_retreat_back=right_retreat_back,
                           right_retreat=right_retreat,
                           left_raise=left_raise, left_clear=left_clear,
                           left_high=left_high, left_pass=left_pass,
                           left_upright_rotation=left_upright_rotation,
                           left_tilt_rotation=left_tilt_rotation,
                           left_above=left_pass, left_drop=left_pass,
                           left_release_q=left_pass,
                           left_lift_after_release=left_pass,
                           left_clear_after_release=left_pass,
                           handoff_planned=False, placement_planned=False,
                           retreat_planned=False,
                           handoff_failed=False)


def next_start(rng):
    # The bottle stays inside the rim, within the pickup range that has
    # reliable finger contact as well as a valid IK solution.
    for _ in range(100):
        start = (pickup_center[0] + rng.uniform(-0.012, 0.012),
                 pickup_center[1] + rng.uniform(-0.012, 0.012), platform_top)
        try:
            return start, build_plan(start)
        except RuntimeError:
            continue
    raise RuntimeError("No reachable bottle position found on the platform")


rng = random.Random()
plan = build_plan(start_bottle)
cycle_start = robot.getTime()
reset_start = None
reset_from = None
cycle_number = 1
print(f"cycle {cycle_number}: bottle start={start_bottle}", flush=True)
previous_stage = None
next_report = 0.0
captured = set()

while robot.step(step_ms) != -1:
    now = robot.getTime()
    if reset_start is not None:
        reset_progress = (now - reset_start) / 5.0
        if reset_progress < 1.0:
            command("right", mix(reset_from["right"], home["right"], reset_progress), 0.75)
            command("left", mix(reset_from["left"], home["left"], reset_progress), 0.75)
            continue
        command("right", home["right"], 0.75)
        command("left", home["left"], 0.75)
        if start_next_episode(robot, bottle, crate, crate_position,
                              crate_rotation, platform_top):
            break
        crate_shift = math.dist(tuple(crate.getPosition()), crate_position)
        if crate_shift > 0.01:
            print(f"cycle {cycle_number}: crate moved {crate_shift:.3f} m during reset",
                  flush=True)
        start_bottle, plan = next_start(rng)
        crate_field.setSFVec3f(list(crate_position))
        crate_rotation_field.setSFRotation(list(crate_rotation))
        crate.resetPhysics()
        bottle_translation_field.setSFVec3f(list(start_bottle))
        bottle_rotation_field.setSFRotation([0, 0, 1, 0])
        bottle.resetPhysics()
        cycle_number += 1
        cycle_start = now
        reset_start = None
        previous_stage = None
        next_report = 0.0
        captured.clear()
        print(f"cycle {cycle_number}: bottle start={start_bottle}", flush=True)

    t = now - cycle_start
    if t >= 33.0:
        bottle_position = tuple(bottle.getPosition())
        crate_now = tuple(crate.getPosition())
        placed = (abs(bottle_position[0] - crate_now[0]) < crate_size[0] / 2 - 0.035
                  and abs(bottle_position[1] - crate_now[1]) < crate_size[1] / 2 - 0.035
                  and abs(bottle_position[2] - crate_now[2]) < 0.035
                  and bottle.getOrientation()[8] > 0.9)
        if placed or t >= 37.0:
            print(f"cycle {cycle_number}: {'success' if placed else 'failed'}, resetting arms", flush=True)
            reset_from = {
                side: {name: sensor.getValue() for name, sensor in sensors[side].items()}
                for side in ("left", "right")
            }
            reset_start = now
            continue

    if t >= 16.0 and not plan.handoff_planned:
        # The bottle shifts and tilts in the physical right-hand grasp. Aim at
        # its measured base instead of assuming it followed the right TCP.
        left_handoff = add(tuple(bottle.getPosition()), (0.025, 0.03, 0.0))
        plan.left_pass = target("left", left_handoff, plan.left_pass,
                                plan.left_tilt_rotation)
        plan.handoff_planned = True
        print(f"measured left handoff target={left_handoff}", flush=True)
    if t >= 22.0 and not plan.placement_planned:
        left_tcp, left_actual_rotation = measured_pose("left")
        left_bottle_offset = subtract(tuple(bottle.getPosition()), left_tcp)
        if sum(value * value for value in left_bottle_offset) > 0.12 ** 2:
            plan.handoff_failed = True
            print("Handoff failed: bottle is no longer in the left gripper", flush=True)
        else:
            local_bottle_offset = rotate(transpose(left_actual_rotation), left_bottle_offset)
            upright_bottle_offset = rotate(plan.left_upright_rotation, local_bottle_offset)
            plan.left_above = target("left", subtract(above_bottle, upright_bottle_offset),
                                     plan.left_pass, plan.left_upright_rotation, tolerance=0.04)
            plan.left_drop = target("left", subtract(placed_bottle, upright_bottle_offset),
                                    plan.left_above, plan.left_upright_rotation, tolerance=0.04)
            print(f"measured left bottle offset={left_bottle_offset}", flush=True)
        plan.placement_planned = True
    if t >= 28.0 and not plan.handoff_failed and not plan.retreat_planned:
        # Start from the measured release pose. The placement IK can leave a
        # few centimetres of TCP error, so lifting from its planned pose makes
        # the fingers drift sideways into the crate rim.
        plan.left_release_q = {
            name: sensor.getValue() for name, sensor in sensors["left"].items()
        }
        release_tcp = chains["left"].pose(plan.left_release_q)[0]
        lift_tcp = add(release_tcp, (0.0, 0.0, 0.22))
        plan.left_lift_after_release = target(
            "left", lift_tcp, plan.left_release_q, tolerance=0.015)
        clear_tcp = (lift_tcp[0], crate_position[1] - crate_size[1] / 2 - 0.12,
                     lift_tcp[2])
        plan.left_clear_after_release = target(
            "left", clear_tcp, plan.left_lift_after_release, tolerance=0.015)
        plan.retreat_planned = True
    if plan.handoff_failed:
        stage = "handoff failed"
        right_q, left_q = plan.right_retreat, plan.left_pass
        right_open, left_open = 0.75, 0.0
    elif t < 3.0:
        stage = "clear table"
        right_q = mix(home["right"], plan.right_clear, elapsed(t, 0.0, 3.0))
        left_q = mix(home["left"], plan.left_raise, elapsed(t, 0.0, 3.0))
        right_open, left_open = 0.75, 0.75
    elif t < 5.0:
        stage = "raise gripper"
        right_q = mix(plan.right_clear, plan.right_high, elapsed(t, 3.0, 5.0))
        left_q = mix(plan.left_raise, plan.left_clear, elapsed(t, 3.0, 5.0))
        right_open, left_open = 0.75, 0.75
    elif t < 8.0:
        stage = "approach above bottle"
        right_q = mix(plan.right_high, plan.right_above, elapsed(t, 5.0, 8.0))
        left_q = mix(plan.left_clear, plan.left_high, elapsed(t, 5.0, 8.0))
        right_open, left_open = 0.75, 0.75
    elif t < 10.0:
        stage = "lower to bottle"
        right_q = mix(plan.right_above, plan.right_grasp, elapsed(t, 8.0, 10.0))
        left_q = plan.left_high
        right_open, left_open = 0.75, 0.75
    elif t < 11.0:
        stage = "right grip"
        right_q, left_q = plan.right_grasp, plan.left_high
        right_open = 0.75 * (1.0 - elapsed(t, 10.0, 11.0))
        left_open = 0.75
    elif t < 13.0:
        stage = "lift"
        right_q = mix(plan.right_grasp, plan.right_lift, elapsed(t, 11.0, 13.0))
        left_q = plan.left_high
        right_open, left_open = 0.0, 0.75
    elif t < 16.0:
        stage = "tilt bottle 90 degrees during right handoff"
        right_q = mix(plan.right_lift, plan.right_pass, elapsed(t, 13.0, 16.0))
        left_q = plan.left_high
        right_open, left_open = 0.0, 0.75
    elif t < 18.0:
        stage = "left approach at bottle tilt"
        right_q = plan.right_pass
        left_q = mix(plan.left_high, plan.left_pass, elapsed(t, 16.0, 18.0))
        right_open, left_open = 0.0, 0.75
    elif t < 19.0:
        stage = "left grip"
        right_q, left_q = plan.right_pass, plan.left_pass
        right_open = 0.0
        left_open = 0.75 * (1.0 - elapsed(t, 18.0, 19.0))
    elif t < 20.0:
        stage = "right release"
        right_q, left_q = plan.right_pass, plan.left_pass
        right_open = 0.75 * elapsed(t, 19.0, 20.0)
        left_open = 0.0
    elif t < 21.0:
        stage = "withdraw right fingers from bottle"
        right_q = mix(plan.right_pass, plan.right_retreat_back,
                      elapsed(t, 20.0, 21.0))
        left_q = plan.left_pass
        right_open, left_open = 0.75, 0.0
    elif t < 22.0:
        stage = "lift right clear of bottle"
        right_q = mix(plan.right_retreat_back, plan.right_retreat,
                      elapsed(t, 21.0, 22.0))
        left_q = plan.left_pass
        right_open, left_open = 0.75, 0.0
    elif t < 25.0:
        stage = "carry and turn bottle upright"
        right_q = plan.right_retreat
        left_q = mix(plan.left_pass, plan.left_above, elapsed(t, 22.0, 25.0))
        right_open, left_open = 0.75, 0.0
    elif t < 27.0:
        stage = "lower into crate"
        right_q = plan.right_retreat
        left_q = mix(plan.left_above, plan.left_drop, elapsed(t, 25.0, 27.0))
        right_open, left_open = 0.75, 0.0
    elif t < 28.0:
        stage = "release"
        right_q, left_q = plan.right_retreat, plan.left_drop
        right_open = 0.75
        left_open = 0.75 * elapsed(t, 27.0, 28.0)
    elif t < 30.0:
        stage = "lift left vertically above crate"
        right_q = plan.right_retreat
        left_q = mix(plan.left_release_q, plan.left_lift_after_release,
                     elapsed(t, 28.0, 30.0))
        right_open, left_open = 0.75, 0.75
    elif t < 32.0:
        stage = "move left away from crate"
        right_q = plan.right_retreat
        left_q = mix(plan.left_lift_after_release, plan.left_clear_after_release,
                     elapsed(t, 30.0, 32.0))
        right_open, left_open = 0.75, 0.75
    else:
        stage = "complete"
        right_q, left_q = plan.right_retreat, plan.left_clear_after_release
        right_open, left_open = 0.75, 0.75

    command("right", right_q, right_open)
    command("left", left_q, left_open)

    for moment in (11, 18, 30):
        if t >= moment and moment not in captured:
            robot.exportImage(f"/tmp/openarm_grasp_{moment}.png", 90)
            captured.add(moment)

    if stage != previous_stage:
        print(f"[{style_prefix}] t={t:.1f}s: {stage}", flush=True)
        previous_stage = stage
    if t >= next_report and t <= 33.0:
        print(f"t={t:.1f}s, bottle={tuple(round(x, 3) for x in bottle.getPosition())}, "
              f"bottle_up={tuple(round(bottle.getOrientation()[i], 3) for i in (2, 5, 8))}, "
              f"right_tip={tuple(round(x, 3) for x in measured_tcp('right'))}, "
              f"left_tip={tuple(round(x, 3) for x in measured_tcp('left'))}, "
              f"left_goal={tuple(round(x, 3) for x in chains['left'].pose(left_q)[0])}, "
              f"crate={tuple(round(x, 3) for x in crate.getPosition())}, "
              f"right_fingers={tuple(round(s.getValue(), 3) for s in finger_sensors['right'])}, "
              f"left_fingers={tuple(round(s.getValue(), 3) for s in finger_sensors['left'])}", flush=True)
        next_report += 2.0
