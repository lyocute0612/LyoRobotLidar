"""Approximate URDF for inspecting the virtual steerable servos and wheels."""

from xml.etree import ElementTree as xml

from .ros_runtime import ros, supervise, write_yaml


def robot_description():
    robot = xml.Element("robot", name="lyo_x3_sim")

    def add_link(name, geometry=None):
        link = xml.SubElement(robot, "link", name=name)
        if geometry:
            visual = xml.SubElement(link, "visual")
            name, dimensions = geometry
            xml.SubElement(xml.SubElement(visual, "geometry"), name, dimensions)

    def add_joint(name, parent, child, origin, axis=None, limits=None):
        kind = "revolute" if limits else "continuous" if axis else "fixed"
        joint = xml.SubElement(robot, "joint", name=name, type=kind)
        xml.SubElement(joint, "parent", link=parent)
        xml.SubElement(joint, "child", link=child)
        xml.SubElement(joint, "origin", xyz=origin)
        if axis:
            xml.SubElement(joint, "axis", xyz=axis)
        if limits:
            xml.SubElement(joint, "limit", lower=limits[0], upper=limits[1], effort="1", velocity="5")

    add_link("base_footprint")
    add_link("base_link", ("box", {"size": ".30 .23 .05"}))
    add_joint("chassis", "base_footprint", "base_link", "0 0 .08")
    add_link("imu_frame")
    add_joint("imu_mount", "base_link", "imu_frame", "0 0 .031")
    for wheel, origin in enumerate((".11 .135 -.032", "-.11 .135 -.032",
                                    ".11 -.135 -.032", "-.11 -.135 -.032"), 1):
        name, wheel_link = f"wheel_{wheel}", f"wheel_{wheel}_link"
        add_link(wheel_link, ("sphere", {"radius": ".048"}))
        add_joint(name, "base_link", wheel_link, origin, "0 1 0")
    add_link("servo_pan")
    add_link("servo_tilt", ("box", {"size": ".04 .05 .03"}))
    add_joint("servo_s1", "base_link", "servo_pan", ".08 0 .04", "0 0 1", ("-1.5708", "1.5708"))
    add_joint("servo_s2", "servo_pan", "servo_tilt", "0 0 .018", "0 1 0", ("-1.5708", ".3491"))
    return xml.tostring(robot, encoding="unicode")


def run_sim_model(state):
    path = write_yaml(state, "robot-model.yaml", {"/**": {"ros__parameters": {
        "robot_description": robot_description(), "publish_frequency": 15.
    }}})
    return supervise([ros("run", "robot_state_publisher", "robot_state_publisher",
                          "--ros-args", "--params-file", path)])
