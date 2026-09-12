"""Prepare PX4 Standard VTOL for deterministic replay with moving rotors."""

import xml.etree.ElementTree as ET


def prepare_px4_vtol_sdf(sdf_path):
    root = ET.parse(sdf_path).getroot()
    model = root.find("model")
    if model is None:
        raise ValueError("PX4 Standard VTOL SDF contains no <model>")

    # The workbook supplies the complete state trajectory. Keep only PX4's
    # motor plugins so the propellers still have their normal first-order
    # motor dynamics; remove avionics, MAVLink, sensor and aerodynamic plugins
    # that would require SITL or compete with the commanded Excel pose.
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "include":
                parent.remove(child)
            elif (
                child.tag == "plugin"
                and child.attrib.get("filename") != "libgazebo_motor_model.so"
            ):
                parent.remove(child)

    # Removing included GPS/airspeed models also requires removing their
    # fixed joints.  Otherwise Gazebo rejects the SDF because those joints
    # still reference links such as gps::link and airspeed::link.
    local_links = {link.attrib.get("name") for link in model.findall("link")}
    for joint in list(model.findall("joint")):
        parent_name = joint.findtext("parent", default="")
        child_name = joint.findtext("child", default="")
        if parent_name not in local_links or child_name not in local_links:
            model.remove(joint)

    for link in model.findall("link"):
        link_name = link.attrib.get("name", "")
        if link_name.startswith("rotor_"):
            # The stock model relies on its motor plugins continuously
            # driving through contact.  Those plugins are intentionally
            # removed for deterministic replay, so overlapping rotor/contact
            # geometry can otherwise stop the rear visual rotors.  Rotor
            # collision is unnecessary for this trajectory visualisation.
            for collision in list(link.findall("collision")):
                link.remove(collision)
        gravity = link.find("gravity")
        if gravity is None:
            gravity = ET.SubElement(link, "gravity")
        gravity.text = "false"
        kinematic = link.find("kinematic")
        if kinematic is None:
            kinematic = ET.SubElement(link, "kinematic")
        # Gazebo must be able to integrate the revolute rotor joints.  Keeping
        # every link kinematic makes SetJointProperties report success while
        # the measured rotor rate remains exactly zero.  The base stays
        # kinematic for exact Excel pose replay; child links remain dynamic so
        # their joints can visibly rotate with the aircraft.
        kinematic.text = "true" if link_name == "base_link" else "false"

    return ET.tostring(root, encoding="unicode")
