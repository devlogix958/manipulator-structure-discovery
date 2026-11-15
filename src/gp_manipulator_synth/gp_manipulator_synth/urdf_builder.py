
import xml.dom.minidom as minidom
import xml.etree.ElementTree as ET
from gp_manipulator_synth.kinematics import BASE_HEIGHT, JOINT_LIMIT


AXIS_XYZ = {"X": "1 0 0", "Y": "0 1 0", "Z": "0 0 1"}


# RGBA color palette
COLORS = {
    "mat_base": "0.25 0.25 0.28 1.0",   # Dark gray base
    "mat_joint": "0.08 0.08 0.08 1.0",  # Black joints
    "mat_link": "0.95 0.95 0.95 1.0",   # White links
    "mat_ee": "0.95 0.10 0.85 1.0",    # Pink end-effector
}


def add_visual(link, shape, size, xyz, mat_name):
    v = ET.SubElement(link, "visual")
    ET.SubElement(v, "origin", xyz=xyz, rpy="0 0 0")
    ET.SubElement(ET.SubElement(v, "geometry"), shape, **size)
    mat = ET.SubElement(v, "material", name=mat_name)
    ET.SubElement(mat, "color", rgba=COLORS[mat_name])


def build_urdf(genes, name="gp_synthesized_arm"):
    robot = ET.Element("robot", name=name)

    # Robot base
    base = ET.SubElement(robot, "link", name="base_link")
    add_visual(
        base,
        "cylinder",
        {"radius": "0.07", "length": f"{BASE_HEIGHT:.4f}"},
        f"0 0 {BASE_HEIGHT / 2:.4f}",
        "mat_base",
    )

    parent, offset = "base_link", BASE_HEIGHT

    for i, (axis, length) in enumerate(genes, start=1):
        # 1. Revolute joint + black joint sphere (separate link to prevent RViz from mixing colors)
        j = ET.SubElement(robot, "joint", name=f"joint_{i}", type="revolute")
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=f"joint_sphere_{i}")
        ET.SubElement(j, "origin", xyz=f"0 0 {offset:.4f}", rpy="0 0 0")
        ET.SubElement(j, "axis", xyz=AXIS_XYZ[axis])
        ET.SubElement(
            j,
            "limit",
            lower=f"{JOINT_LIMIT[0]}",
            upper=f"{JOINT_LIMIT[1]}",
            effort="50",
            velocity="3",
        )

        sphere_link = ET.SubElement(robot, "link", name=f"joint_sphere_{i}")
        add_visual(sphere_link, "sphere", {"radius": "0.042"}, "0 0 0", "mat_joint")

        # 2. White link cylinder (rigidly attached to the joint sphere)
        rod_joint = ET.SubElement(robot, "joint", name=f"rod_fixed_{i}", type="fixed")
        ET.SubElement(rod_joint, "parent", link=f"joint_sphere_{i}")
        ET.SubElement(rod_joint, "child", link=f"link_{i}")
        ET.SubElement(rod_joint, "origin", xyz="0 0 0", rpy="0 0 0")

        rod_link = ET.SubElement(robot, "link", name=f"link_{i}")
        add_visual(
            rod_link,
            "cylinder",
            {"radius": "0.028", "length": f"{length:.4f}"},
            f"0 0 {length / 2:.4f}",
            "mat_link",
        )

        parent, offset = f"link_{i}", length

    # End-effector
    j = ET.SubElement(robot, "joint", name="ee_fixed_joint", type="fixed")
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link="ee_link")
    ET.SubElement(j, "origin", xyz=f"0 0 {offset:.4f}", rpy="0 0 0")

    add_visual(
        ET.SubElement(robot, "link", name="ee_link"),
        "sphere",
        {"radius": "0.045"},
        "0 0 0",
        "mat_ee",
    )

    return minidom.parseString(
        ET.tostring(robot, encoding="utf-8")
    ).toprettyxml(indent="  ")
