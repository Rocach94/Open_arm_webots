"""Enable the robot's optional Webots cameras when present in a world."""

CAMERA_NAMES = ("head_camera", "left_arm_camera", "right_arm_camera")
CAMERA_PERIOD_MS = 64


def enable_cameras(robot, step_ms):
    device_names = {
        robot.getDeviceByIndex(index).getName()
        for index in range(robot.getNumberOfDevices())
    }
    sampling_period = max(CAMERA_PERIOD_MS, step_ms)
    cameras = {}
    for name in CAMERA_NAMES:
        if name in device_names:
            camera = robot.getDevice(name)
            camera.enable(sampling_period)
            cameras[name] = camera
    if cameras:
        print(f"Enabled cameras: {', '.join(cameras)} "
              f"(sampling period {sampling_period} ms)", flush=True)
    return cameras
