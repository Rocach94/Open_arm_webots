"""Small dependency-free position and optional orientation IK for OpenArm."""

import math
import xml.etree.ElementTree as ET


def identity():
    return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def multiply(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def rotate(r, v):
    return tuple(sum(r[i][j] * v[j] for j in range(3)) for i in range(3))


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def rotation_delta(current, desired):
    """Small world-frame rotation that turns current axes toward desired axes."""
    turns = [cross(tuple(current[i][j] for i in range(3)),
                   tuple(desired[i][j] for i in range(3))) for j in range(3)]
    return tuple(0.5 * sum(turn[i] for turn in turns) for i in range(3))


def axis_angle(axis, angle):
    x, y, z = axis
    c, s, d = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return (
        (c + x * x * d, x * y * d - z * s, x * z * d + y * s),
        (y * x * d + z * s, c + y * y * d, y * z * d - x * s),
        (z * x * d - y * s, z * y * d + x * s, c + z * z * d),
    )


def rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    return multiply(
        axis_angle((0, 0, 1), yaw),
        multiply(axis_angle((0, 1, 0), pitch), axis_angle((1, 0, 0), roll)),
    )


def solve_3x3(a, b):
    return solve_linear(a, b)


def solve_linear(a, b):
    size = len(b)
    rows = [[*a[i], b[i]] for i in range(size)]
    for col in range(size):
        pivot = max(range(col, size), key=lambda row: abs(rows[row][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        factor = rows[col][col]
        if abs(factor) < 1e-12:
            raise ValueError("Singular IK system")
        for j in range(col, size + 1):
            rows[col][j] /= factor
        for row in range(size):
            if row == col:
                continue
            factor = rows[row][col]
            for j in range(col, size + 1):
                rows[row][j] -= factor * rows[col][j]
    return tuple(rows[i][size] for i in range(size))


class ArmChain:
    def __init__(self, urdf_path, side, root_yaw=math.pi / 2):
        root = ET.parse(urdf_path).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        link = f"openarm_{side}_ee_base_link"
        self.joints = []
        while link in by_child:
            element = by_child[link]
            origin = element.find("origin")
            axis = element.find("axis")
            limit = element.find("limit")
            self.joints.append({
                "name": element.get("name"),
                "type": element.get("type"),
                "xyz": tuple(float(x) for x in origin.get("xyz", "0 0 0").split()),
                "rpy": tuple(float(x) for x in origin.get("rpy", "0 0 0").split()),
                "axis": tuple(float(x) for x in axis.get("xyz").split()) if axis is not None else (0, 0, 1),
                "limits": (float(limit.get("lower")), float(limit.get("upper"))) if limit is not None else None,
            })
            link = element.find("parent").get("link")
        self.joints.reverse()
        self.root_rotation = axis_angle((0, 0, 1), root_yaw)
        self.motor_names = [j["name"] for j in self.joints if j["type"] == "revolute"]
        self.active_names = [f"openarm_{side}_joint{i}" for i in range(1, 5)]
        self.limits = {j["name"]: j["limits"] for j in self.joints if j["limits"] is not None}

    def pose(self, positions, tcp=(0.0, 0.0, -0.16)):
        p = (0.0, 0.0, 0.0)
        r = self.root_rotation
        for joint in self.joints:
            p = add(p, rotate(r, joint["xyz"]))
            r = multiply(r, rpy_matrix(joint["rpy"]))
            if joint["type"] == "revolute":
                r = multiply(r, axis_angle(joint["axis"], positions.get(joint["name"], 0.0)))
        return add(p, rotate(r, tcp)), r

    def inverse(self, target, seed=None, max_iterations=120, orientation=None):
        q = {name: 0.0 for name in self.motor_names}
        if seed:
            q.update(seed)
        active_names = self.motor_names if orientation is not None else self.active_names
        orientation_weight = 0.15
        for _ in range(max_iterations):
            point, current_rotation = self.pose(q)
            position_error = tuple(target[i] - point[i] for i in range(3))
            rotation_error = rotation_delta(current_rotation, orientation) if orientation is not None else ()
            error = position_error + tuple(orientation_weight * value for value in rotation_error)
            distance = math.sqrt(sum(e * e for e in position_error))
            if distance < 0.006 and (orientation is None or math.sqrt(sum(e * e for e in rotation_error)) < 0.03):
                break
            columns = []
            for name in active_names:
                q[name] += 0.0001
                moved, moved_rotation = self.pose(q)
                q[name] -= 0.0001
                position_column = tuple((moved[i] - point[i]) / 0.0001 for i in range(3))
                if orientation is not None:
                    turn = rotation_delta(current_rotation, moved_rotation)
                    columns.append(position_column + tuple(orientation_weight * value / 0.0001 for value in turn))
                else:
                    columns.append(position_column)
            damping = 0.025 if orientation is not None else 0.04
            matrix = [
                [sum(column[i] * column[j] for column in columns) + (damping * damping if i == j else 0.0)
                 for j in range(len(error))]
                for i in range(len(error))
            ]
            direction = solve_linear(matrix, error)
            for name, column in zip(active_names, columns):
                change = sum(column[i] * direction[i] for i in range(len(error)))
                change = max(-0.14, min(0.14, change))
                low, high = self.limits[name]
                q[name] = max(low + 0.02, min(high - 0.02, q[name] + change))
        point, _ = self.pose(q)
        residual = math.dist(point, target)
        return q, residual
