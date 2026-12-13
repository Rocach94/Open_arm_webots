"""Switch between the five physical bottle handoff controllers in one world."""

import json
import random


STYLES = (
    "bottle_handoff",
    "bottle_handoff_side",
    "bottle_handoff_neck",
    "bottle_handoff_tilt",
    "bottle_handoff_90",
)

STYLE_DESCRIPTIONS = {
    "bottle_handoff": "top-down body pickup",
    "bottle_handoff_side": "side body pickup",
    "bottle_handoff_neck": "neck clip pickup",
    "bottle_handoff_tilt": "tilted handoff",
    "bottle_handoff_90": "90-degree handoff",
}


def announce_style(robot, style):
    """Print the active style when its controller starts, even from a saved world."""
    number = STYLES.index(style) + 1
    prefix = f"STYLE {number}/5"
    data = robot.getSelf().getField("customData").getSFString()
    if data:
        try:
            state = json.loads(data)
        except ValueError:
            state = {}
        if state.get("mode") == "random_styles":
            prefix = f"EPISODE {state.get('episode', '?')} | {prefix}"
    print(f"=== {prefix}: {STYLE_DESCRIPTIONS[style]} ===", flush=True)
    return prefix


def _choose_style(state):
    remaining = state.get("remaining", [])
    if not remaining:
        remaining = list(STYLES)
        random.shuffle(remaining)
    style = remaining.pop()
    state["remaining"] = remaining
    state["episode"] = state.get("episode", 0) + 1
    return style


def start_first_episode(robot):
    """Called only by the random-style world's initial selector controller."""
    node = robot.getSelf()
    state = {"mode": "random_styles", "episode": 0, "remaining": []}
    style = _choose_style(state)
    node.getField("customData").setSFString(json.dumps(state))
    node.getField("controller").setSFString(style)


def start_next_episode(robot, bottle, crate, crate_position, crate_rotation,
                       platform_top):
    """Reset props and switch controllers after the arms have returned home.

    Returns False in the standalone style worlds, which retain their own
    randomized reset. Webots starts the newly selected controller when the
    Robot.controller field changes.
    """
    node = robot.getSelf()
    data = node.getField("customData").getSFString()
    if not data:
        return False
    try:
        state = json.loads(data)
    except ValueError:
        return False
    if state.get("mode") != "random_styles":
        return False

    # The 90-degree grasp is the narrowest pickup range. Keep every style's
    # starting point in that common part of the marked platform.
    start = (0.19 + random.uniform(-0.006, 0.006),
             0.35 + random.uniform(-0.006, 0.006), platform_top)
    crate.getField("translation").setSFVec3f(list(crate_position))
    crate.getField("rotation").setSFRotation(list(crate_rotation))
    crate.resetPhysics()
    bottle.getField("translation").setSFVec3f(list(start))
    bottle.getField("rotation").setSFRotation([0, 0, 1, 0])
    bottle.resetPhysics()

    style = _choose_style(state)
    node.getField("customData").setSFString(json.dumps(state))
    print(f"Next episode bottle start={start}", flush=True)
    node.getField("controller").setSFString(style)
    robot.step(int(robot.getBasicTimeStep()))
    return True
