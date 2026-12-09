"""Adapt the delivered CAD MJCF without rebuilding its inertias or transforms."""
import copy
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import bootstrap
import mujoco
import numpy as np

LEGS = ("FL", "FR", "RL", "RR")
JOINT_NAMES = tuple(f"{leg}_{kind}" for leg in LEGS for kind in ("yaw", "pitch", "knee"))


def robot_id(cfg):
    return (cfg or {}).get("robot", {}).get("model", "R2")


def require_robot(cfg, expected):
    actual = robot_id(cfg)
    if actual != expected:
        raise ValueError(f"Selected robot is {expected}. These settings belong to {actual}.")


def settings(path=None, robot=None):
    cfg = (copy.deepcopy(path) if isinstance(path, dict) else
           json.loads(Path(path or bootstrap.HERE / "settings.json").read_text()))
    if path is None and robot == "R4":
        from r4_model import configure
        configure(cfg)
    if robot is not None:
        require_robot(cfg, robot)
    if robot_id(cfg) not in ("R2", "R4"):
        raise ValueError("Unknown robot model")
    if robot_id(cfg) == "R4":
        from r4_model import validate_calibration
        validate_calibration(cfg["servo"].get("calibration", {}), JOINT_NAMES)
    if cfg["servo"]["voltage"] != 6.0:
        raise ValueError("This profile is calibrated to published 6 V endpoints; update the motor profile for another voltage.")
    if cfg["control"]["pca_write_mode"] not in ("burst", "individual"):
        raise ValueError("pca_write_mode must be burst or individual")
    if cfg["control"]["i2c_hz"] <= 0 or cfg["robot"]["physics_timestep_s"] <= 0:
        raise ValueError("Clock and timestep must be positive")
    if cfg["robot"]["physics_timestep_s"] > .001:
        raise ValueError("Use a physics step of 1 ms or smaller for the hardware model")
    if cfg["control"]["i2c_hz"] > 400000:
        raise ValueError("The shared MPU6050 bus supports at most 400 kHz")
    if cfg["imu"]["dlpf_cfg"] != 3:
        raise ValueError("This filter profile implements DLPF_CFG=3; changing it needs a matching filter profile")
    if cfg["robot"]["additional_payload_kg"] < 0:
        raise ValueError("Payload cannot be negative")
    if cfg["servo"]["pulse_endpoints_us_assumed"][1] <= cfg["servo"]["pulse_endpoints_us_assumed"][0]:
        raise ValueError("Pulse endpoints must increase")
    return cfg


def build(cfg):
    if robot_id(cfg) == "R4":
        from r4_model import scene
        root = scene(cfg, JOINT_NAMES)
    else:
        root = ET.parse(bootstrap.HERE / "assets" / "cad_scene.xml").getroot()
        root.find("compiler").set("meshdir", str(bootstrap.HERE / "assets"))
        root.remove(root.find("keyframe"))
    root.set("model", f"{robot_id(cfg)} MG996R - PCA9685 - MPU6050")
    root.find("option").set("timestep", str(cfg["robot"]["physics_timestep_s"]))
    root.find("option").set("iterations", "80")
    actuators = root.find("actuator")
    actuators.clear()
    stall = cfg["servo"]["stall_torque_nm"]
    for name in JOINT_NAMES:
        joint = root.find(f".//joint[@name='{name}']")
        joint.set("actuatorfrcrange", f"{-stall} {stall}")
        joint.set("damping", "0")  # Motor back-EMF is modelled in hardware.py.
        joint.set("frictionloss", str(cfg["servo"]["joint_friction_nm_estimated"]))
        joint.set("armature", str(cfg["servo"]["joint_armature_kg_m2_estimated"]))
        ET.SubElement(actuators, "motor", name=name + "_motor", joint=name,
                      ctrllimited="true", ctrlrange=f"{-stall} {stall}", gear="1")
    world = root.find("worldbody")
    for item in list(world):
        if item.tag in ("geom", "light"):
            world.remove(item)
    terrain = ET.parse(bootstrap.HERE / "assets" / "legacy_terrain.xml").getroot()
    for item in terrain.find("asset"):
        root.find("asset").append(copy.deepcopy(item))
    for item in terrain.find("worldbody"):
        if item.tag in ("geom", "light"):
            world.append(copy.deepcopy(item))
    if cfg["robot"].get("lab_circuit"):
        from lab_track import add_track
        add_track(world)
    for geom in root.findall(".//geom"):
        if geom.get("mesh", "").startswith("cad_raw"):
            if geom.get("rgba") is None:
                geom.set("rgba", "0.12 0.48 0.58 1")
        elif geom.get("contype") != "0":
            geom.set("group", "3" if geom not in list(world) else "0")
            geom.set("solref", "0.008 1")
            geom.set("friction", " ".join(map(str, cfg["robot"]["foot_friction_estimated"])))
    if "validation_course_seed" in cfg["robot"]:
        from validation_course import add_course
        add_course(world, cfg["robot"]["validation_course_seed"])
    if cfg["robot"].get("lab_visuals"):
        floor = root.find(".//texture[@name='floor_grid']")
        floor.set("rgb1", ".19 .23 .25")
        floor.set("rgb2", ".21 .26 .28")
        ET.SubElement(root.find("asset"), "texture", type="skybox", builtin="gradient",
                      rgb1=".10 .17 .21", rgb2=".34 .41 .44", width="128", height="768")
        for geom in world.iter("geom"):
            mesh = geom.get("mesh", "")
            if mesh.endswith("_servo"):
                geom.set("rgba", ".12 .16 .18 1")
            elif mesh.endswith(("_horn", "_bearing", "_sleeve")):
                geom.set("rgba", ".66 .72 .74 1")
            elif mesh.startswith("cad_raw-"):
                geom.set("rgba", ".25 .64 .55 1")
    base = root.find(".//body[@name='floating_robot']")
    if cfg["robot"].get("deployment"):
        # The payload is a separate free body with real contacts on the printed deck.
        # Append after the articulated robot, preserving joint indices and actor inputs.
        floor = ET.SubElement(world, "body", name="practice_floor", mocap="true", pos="0 -15 .18")
        ET.SubElement(floor, "geom", name="practice_surface", type="box", size="6 3 .015",
                      friction=".7 .01 .001", mass="0")
        strip = ET.SubElement(world, "body", name="door_strip", mocap="true", pos=".34 -15 .20")
        ET.SubElement(strip, "geom", type="box", size=".022 1.2 .005", friction=".7 .01 .001",mass="0")
        if cfg["robot"].get("loose_payload"):
            item = ET.SubElement(world, "body", name="carry_item", pos="0 -15 1")
            ET.SubElement(item, "freejoint", name="item_free")
            ET.SubElement(item, "geom", type="box", name="item_box", size=".024 .019 .02",
                          mass=".15", rgba=".94 .62 .17 1", friction=".5 .005 .001")
    imu = cfg["imu"]
    ET.SubElement(base, "site", name="imu", pos=" ".join(map(str, imu["mount_position_m_assumed"])),
                  quat=" ".join(map(str, imu["mount_quaternion_wxyz_assumed"])), size="0.004", rgba="0 1 0 0")
    ET.SubElement(base, "geom", name="front_marker", type="box", pos="0.087 0 -0.019",
                  size="0.008 0.025 0.002", rgba="1 0.85 0.2 1", contype="0", conaffinity="0", mass="0")
    payload = cfg["robot"]["additional_payload_kg"]
    if payload > 0:
        body = ET.SubElement(base, "body", name="optional_payload",
                             pos=" ".join(map(str, cfg["robot"]["payload_position_m_assumed"])))
        ET.SubElement(body, "geom", type="box", size=" ".join(map(str, cfg["robot"]["payload_box_halfsize_m_assumed"])),
                      mass=str(payload), group="2", rgba="0.5 0.2 0.5 1", contype="0", conaffinity="0")
    for leg in LEGS:
        lower = root.find(f".//body[@name='{leg}_lower']")
        foot = lower.find(f"geom[@name='{leg}_lower_foot']")
        ET.SubElement(lower, "site", name=leg + "_foot", pos=foot.get("pos"), size="0.003", rgba="1 0 0 0")
    sensors = ET.SubElement(root, "sensor")
    ET.SubElement(sensors, "accelerometer", name="imu_acceleration", site="imu")
    ET.SubElement(sensors, "gyro", name="imu_gyro", site="imu")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1440", offheight="900")
    ET.SubElement(visual, "quality", shadowsize="2048")
    ET.SubElement(visual, "headlight", ambient="0.35 0.35 0.35", diffuse="0.7 0.7 0.7", specular="0.15 0.15 0.15")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class JointMap:
    def __init__(self, model):
        self.ids = np.array([model.joint(n).id for n in JOINT_NAMES])
        self.qpos = model.jnt_qposadr[self.ids]
        self.dofs = model.jnt_dofadr[self.ids]
        self.limits = model.jnt_range[self.ids].copy()
        self.actuators = np.array([model.actuator(n + "_motor").id for n in JOINT_NAMES])
