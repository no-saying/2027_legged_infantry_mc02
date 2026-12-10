#!/usr/bin/env python3
"""Build a MuJoCo MJCF model from the connector editor exports."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = ROOT / "urdf" / "urdf总装_connected.urdf"
ACTUATOR_PATH = ROOT / "mjcf" / "mujoco_actuators.xml"
CLOSURE_PATH = ROOT / "mjcf" / "mujoco_closures.xml"
OUTPUT_PATH = ROOT / "mjcf" / "urdf总装_mujoco.xml"


def values(node: ET.Element | None, attribute: str, fallback: str = "0 0 0") -> list[float]:
    return [float(value) for value in (node.get(attribute, fallback) if node is not None else fallback).split()]


def fmt(items: list[float]) -> str:
    return " ".join(f"{item:.12g}" for item in items)


def quat_from_rpy(rpy: list[float]) -> list[float]:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def quat_multiply(a: list[float], b: list[float]) -> list[float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def quat_rotate(quaternion: list[float], vector: list[float]) -> list[float]:
    w, x, y, z = quaternion
    vx, vy, vz = vector
    return [
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    ]


def set_pose(target: ET.Element, origin: ET.Element | None) -> None:
    if origin is None:
        return
    position = values(origin, "xyz")
    quaternion = quat_from_rpy(values(origin, "rpy"))
    target.set("pos", fmt(position))
    target.set("quat", fmt(quaternion))


def inertia_in_link_frame(inertia: ET.Element, origin: ET.Element | None) -> list[float]:
    ixx, iyy, izz, ixy, ixz, iyz = [
        float(inertia.get(key, "0")) for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    ]
    tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    if origin is not None:
        qw, qx, qy, qz = quat_from_rpy(values(origin, "rpy"))
        rotation = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ])
        tensor = rotation @ tensor @ rotation.T
    return [tensor[0, 0], tensor[1, 1], tensor[2, 2], tensor[0, 1], tensor[0, 2], tensor[1, 2]]


def main() -> None:
    robot = ET.parse(URDF_PATH).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = robot.findall("joint")
    incoming = {joint.find("child").get("link"): joint for joint in joints}
    children: dict[str, list[ET.Element]] = {name: [] for name in links}
    for joint in joints:
        children[joint.find("parent").get("link")].append(joint)
    roots = [name for name in links if name not in incoming]
    if len(roots) != 1:
        raise ValueError(f"Expected one root link, found {roots}")

    closure_root = ET.parse(CLOSURE_PATH).getroot()
    closure_groups: dict[str, list[ET.Element]] = {}
    for connect in closure_root.findall("connect"):
        closure_groups.setdefault(connect.get("name").rsplit("_", 1)[0], []).append(connect)
    world_pose: dict[str, tuple[list[float], list[float]]] = {roots[0]: ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])}

    def resolve_world_poses(link_name: str) -> None:
        parent_position, parent_quaternion = world_pose[link_name]
        for joint in children[link_name]:
            child_name = joint.find("child").get("link")
            origin = joint.find("origin")
            local_position = values(origin, "xyz")
            local_quaternion = quat_from_rpy(values(origin, "rpy"))
            offset = quat_rotate(parent_quaternion, local_position)
            world_pose[child_name] = (
                [a + b for a, b in zip(parent_position, offset)],
                quat_multiply(parent_quaternion, local_quaternion),
            )
            resolve_world_poses(child_name)

    resolve_world_poses(roots[0])

    def link_pair(a: str, b: str) -> frozenset[str]:
        return frozenset((a, b))

    closures_by_pair: dict[frozenset[str], tuple[list[float], list[float]]] = {}
    for group in closure_groups.values():
        if len(group) != 2:
            raise ValueError(f"Expected two anchor points per closure axis, got {len(group)}")
        first, second = (values(item, "anchor") for item in group)
        axis = [b - a for a, b in zip(first, second)]
        length = math.sqrt(sum(component * component for component in axis))
        if length < 1e-9:
            raise ValueError("Closure axis anchors are coincident")
        axis = [component / length for component in axis]
        pivot = [(a + b) / 2 for a, b in zip(first, second)]
        closures_by_pair[link_pair(group[0].get("body1"), group[0].get("body2"))] = (pivot, axis)

    promoted_hinges: dict[frozenset[str], tuple[ET.Element, list[float], list[float]]] = {}
    for joint in joints:
        if joint.get("type") != "fixed":
            continue
        parent_name = joint.find("parent").get("link")
        child_name = joint.find("child").get("link")
        closure = closures_by_pair.get(link_pair(parent_name, child_name))
        if closure is None:
            continue
        pivot_world, axis_world = closure
        child_position, child_quaternion = world_pose[child_name]
        inverse_quaternion = [child_quaternion[0], -child_quaternion[1], -child_quaternion[2], -child_quaternion[3]]
        local_pivot_offset = [a - b for a, b in zip(pivot_world, child_position)]
        local_pivot = quat_rotate(inverse_quaternion, local_pivot_offset)
        local_axis = quat_rotate(inverse_quaternion, axis_world)
        promoted_hinges[link_pair(parent_name, child_name)] = (joint, local_pivot, local_axis)

    mjcf = ET.Element("mujoco", {"model": robot.get("name", "robot")})
    ET.SubElement(mjcf, "compiler", {"angle": "radian", "meshdir": "../meshes", "balanceinertia": "false"})
    ET.SubElement(mjcf, "option", {"timestep": "0.002", "gravity": "0 0 0", "integrator": "implicitfast"})
    defaults = ET.SubElement(mjcf, "default")
    ET.SubElement(defaults, "joint", {"damping": "0.01"})
    ET.SubElement(defaults, "geom", {"contype": "1", "conaffinity": "1", "group": "0", "density": "0"})

    asset = ET.SubElement(mjcf, "asset")
    mesh_ids: dict[str, str] = {}
    for index, link in enumerate(links.values()):
        visual = link.find("visual")
        mesh = visual.find("geometry/mesh") if visual is not None else None
        if mesh is None:
            continue
        filename = mesh.get("filename")
        mesh_name = f"mesh_{index}"
        mesh_ids[link.get("name")] = mesh_name
        ET.SubElement(asset, "mesh", {"name": mesh_name, "file": filename})

    worldbody = ET.SubElement(mjcf, "worldbody")

    def add_link_body(link_name: str, parent: ET.Element, joint: ET.Element | None) -> None:
        link = links[link_name]
        body_attrs = {"name": link_name}
        if joint is not None:
            set_pose_attrs = ET.Element("pose")
            set_pose(set_pose_attrs, joint.find("origin"))
            body_attrs["pos"] = set_pose_attrs.get("pos", "0 0 0")
            body_attrs["quat"] = set_pose_attrs.get("quat", "1 0 0 0")
        body = ET.SubElement(parent, "body", body_attrs)

        inertial = link.find("inertial")
        if inertial is not None:
            inertial_origin = inertial.find("origin")
            attrs = {
                "mass": inertial.find("mass").get("value"),
            }
            inertia = inertial.find("inertia")
            attrs["fullinertia"] = fmt(inertia_in_link_frame(inertia, inertial_origin))
            inertial_node = ET.SubElement(body, "inertial", attrs)
            if inertial_origin is not None:
                inertial_node.set("pos", fmt(values(inertial_origin, "xyz")))

        visual = link.find("visual")
        mesh_id = mesh_ids.get(link_name)
        if visual is not None and mesh_id:
            geom = ET.SubElement(body, "geom", {"type": "mesh", "mesh": mesh_id})
            set_pose(geom, visual.find("origin"))
            color = visual.find("material/color")
            if color is not None:
                geom.set("rgba", color.get("rgba"))

        promoted = promoted_hinges.get(link_pair(joint.find("parent").get("link"), link_name)) if joint is not None else None
        if promoted is not None:
            source_joint, pivot, axis = promoted
            ET.SubElement(body, "joint", {
                "name": source_joint.get("name"), "type": "hinge", "pos": fmt(pivot),
                "axis": fmt(axis), "limited": "false",
            })
        elif joint is not None and joint.get("type") in ("continuous", "revolute"):
            joint_attrs = {
                "name": joint.get("name"),
                "type": "hinge",
                "axis": fmt(values(joint.find("axis"), "xyz", "1 0 0")),
            }
            limits = joint.find("limit")
            if joint.get("type") == "revolute" and limits is not None:
                joint_attrs["limited"] = "true"
                joint_attrs["range"] = f"{limits.get('lower', '-3.14159')} {limits.get('upper', '3.14159')}"
            else:
                joint_attrs["limited"] = "false"
            ET.SubElement(body, "joint", joint_attrs)

        for child_joint in children[link_name]:
            add_link_body(child_joint.find("child").get("link"), body, child_joint)

    add_link_body(roots[0], worldbody, None)

    equality = ET.SubElement(mjcf, "equality")
    # MuJoCo's connect anchor is expressed in body1's local frame.
    for name, group in closure_groups.items():
        first, second = group
        pair = link_pair(first.get("body1"), first.get("body2"))
        if pair in promoted_hinges:
            continue
        a, b = values(first, "anchor"), values(second, "anchor")
        pivot_world = [(x + y) / 2 for x, y in zip(a, b)]
        body1_position, body1_quaternion = world_pose[first.get("body1")]
        inverse_quaternion = [
            body1_quaternion[0],
            -body1_quaternion[1],
            -body1_quaternion[2],
            -body1_quaternion[3],
        ]
        pivot_offset = [x - y for x, y in zip(pivot_world, body1_position)]
        pivot_local = quat_rotate(inverse_quaternion, pivot_offset)
        ET.SubElement(equality, "connect", {
            "name": name,
            "body1": first.get("body1"),
            "body2": first.get("body2"),
            "anchor": fmt(pivot_local),
            "solref": "0.004 1",
            "solimp": "0.99 0.999 0.001",
        })

    # MuJoCo uses convex hulls for mesh collisions. These mesh pairs already
    # overlap at the exported assembly pose, so exclude them to avoid spurious
    # contact forces while retaining collision checks between other link pairs.
    contact = ET.SubElement(mjcf, "contact")
    mesh_overlap_pairs = [
        ("base_link", "thigh_L"), ("base_link", "shin_L"), ("base_link", "wheel_L"),
        ("base_link", "rocker_L1"), ("base_link", "coupler_L1  "), ("base_link", "rocker_L2"),
        ("base_link", "coupler_L2 "), ("base_link", "thigh_R"), ("base_link", "shin_R"),
        ("base_link", "wheel_R"), ("base_link", "rocker_R1"), ("base_link", "coupler_R1"),
        ("base_link", "rocker_R2"), ("base_link", "coupler_R2"),
        ("coupler_L1  ", "rocker_L2"), ("coupler_L1  ", "wheel_L"),
        ("coupler_L2 ", "shin_L"), ("rocker_L1", "rocker_L2"),
        ("rocker_L2", "shin_L"), ("rocker_L2", "wheel_L"),
        ("coupler_R1", "rocker_R2"), ("coupler_R1", "wheel_R"),
        ("coupler_R2", "shin_R"), ("rocker_R1", "rocker_R2"),
        ("rocker_R2", "shin_R"), ("rocker_R2", "wheel_R"),
    ]
    for body1, body2 in mesh_overlap_pairs:
        ET.SubElement(contact, "exclude", {"body1": body1, "body2": body2})

    actuator = ET.SubElement(mjcf, "actuator")
    actuator_root = ET.parse(ACTUATOR_PATH).getroot()
    for motor in actuator_root.findall("motor"):
        ET.SubElement(actuator, "motor", motor.attrib)

    ET.indent(mjcf, space="  ")
    OUTPUT_PATH.write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(mjcf, encoding="unicode") + "\n",
        encoding="utf-8",
    )
    print(f"{OUTPUT_PATH} (promoted {len(promoted_hinges)} fixed joints to passive hinges)")


if __name__ == "__main__":
    main()
