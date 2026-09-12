"""Build a Gazebo world that preloads every lockstep PX4 VTOL model."""

import os
import xml.etree.ElementTree as ET

import yaml

from uav_sim.excel_workbook import UAV_NAMES, load_workbook
from uav_sim.vtol_dynamics_profile import apply_profile_to_sdf, load_profiles


def _write_text(path, text):
    temporary_path = path + ".tmp"
    with open(temporary_path, "w", encoding="utf-8") as stream:
        stream.write(text)
    os.replace(temporary_path, path)


def prepare_preloaded_vtol_world(
    source_world,
    excel_path,
    models_root,
    output_root,
    ground_z=0.0,
    model_profile="standard",
    profile_config_path=None,
):
    """Return ``(world_path, model_path)`` for one four-VTOL scene.

    Gazebo Classic cannot reliably process several runtime factory requests
    after the first lockstep MAVLink model starts advancing the world. Place
    all independently configured models in the world before its first update.
    """
    source_world = os.path.abspath(os.path.expanduser(source_world))
    excel_path = os.path.abspath(os.path.expanduser(excel_path))
    models_root = os.path.abspath(os.path.expanduser(models_root))
    output_root = os.path.abspath(os.path.expanduser(output_root))
    if not os.path.isfile(source_world):
        raise ValueError("Gazebo world does not exist: %s" % source_world)

    workbook = load_workbook(excel_path)
    scene_root = os.path.join(output_root, "preloaded_lockstep_scene")
    generated_models = os.path.join(scene_root, "models")
    os.makedirs(generated_models, exist_ok=True)

    profile_document = None
    if model_profile != "standard":
        if not profile_config_path:
            raise ValueError("A dynamics profile configuration is required")
        profile_document = load_profiles(profile_config_path)

    profile_report = None
    for index, _uav_name in enumerate(UAV_NAMES):
        source_sdf = os.path.join(
            models_root,
            "models",
            "standard_vtol_gimbal",
            "vtol_%d.sdf" % index,
        )
        if not os.path.isfile(source_sdf):
            raise ValueError("VTOL SDF does not exist: %s" % source_sdf)
        with open(source_sdf, "r", encoding="utf-8") as stream:
            sdf_xml = stream.read()
        if model_profile != "standard":
            sdf_xml, profile_report = apply_profile_to_sdf(
                source_sdf, model_profile, profile_document
            )

        model_directory = os.path.join(
            generated_models, "uav_sim_lockstep_vtol_%d" % index
        )
        os.makedirs(model_directory, exist_ok=True)
        _write_text(os.path.join(model_directory, "model.sdf"), sdf_xml)
        _write_text(
            os.path.join(model_directory, "model.config"),
            """<?xml version="1.0"?>
<model>
  <name>uav_sim_lockstep_vtol_%d</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Generated lockstep PX4 VTOL instance.</description>
</model>
"""
            % index,
        )

    if profile_report is not None:
        with open(
            os.path.join(scene_root, "resolved_profile.yaml"),
            "w",
            encoding="utf-8",
        ) as stream:
            yaml.safe_dump(
                profile_report, stream, allow_unicode=True, sort_keys=False
            )

    world_tree = ET.parse(source_world)
    world_root = world_tree.getroot()
    world = world_root.find("world")
    if world is None:
        raise ValueError("No <world> element in %s" % source_world)
    for index, uav_name in enumerate(UAV_NAMES):
        row = workbook[uav_name][0]
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "name").text = "standard_vtol_%d" % index
        ET.SubElement(include, "uri").text = (
            "model://uav_sim_lockstep_vtol_%d" % index
        )
        # Start every airframe with the first Excel course angle.  The VTOL
        # climbs vertically from this attitude and therefore enters the
        # acceleration corridor without an artificial yaw step.
        ET.SubElement(include, "pose").text = "%.9f %.9f %.9f 0 0 %.9f" % (
            float(row["x"]),
            float(row["y"]),
            float(ground_z),
            float(row["chi"]),
        )

    world_path = os.path.join(scene_root, "combined_world.sdf")
    temporary_world = world_path + ".tmp"
    world_tree.write(temporary_world, encoding="utf-8", xml_declaration=True)
    os.replace(temporary_world, world_path)
    return world_path, generated_models
