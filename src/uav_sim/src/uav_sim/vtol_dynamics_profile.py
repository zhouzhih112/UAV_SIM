"""Create launch-time Standard VTOL SDF variants without editing source models."""

import xml.etree.ElementTree as ET

import yaml


STANDARD_PROFILE = "standard"
MATLAB_25KG_PROFILE = "matlab_25kg_scaled"


def load_profiles(config_path):
    with open(config_path, encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(
        document.get("profiles"), dict
    ):
        raise ValueError("VTOL dynamics profile file must contain a profiles map")
    return document


def _positive(profile, name):
    value = float(profile[name])
    if value <= 0.0:
        raise ValueError("%s must be positive" % name)
    return value


def _set_float(parent, tag, value):
    element = parent.find(tag)
    if element is None:
        raise ValueError("VTOL SDF is missing <%s>" % tag)
    element.text = "%.12g" % float(value)


def apply_profile_to_sdf(sdf_path, profile_name, profile_document):
    """Return profiled SDF XML and a compact parameter report.

    The similarity profile scales mass-dependent forces and inertia together,
    preserving the stock plant's approximate thrust-to-weight ratio, wing
    loading and angular acceleration instead of applying an unflyable literal
    inertia tensor from the abstract MATLAB example.
    """
    profiles = profile_document["profiles"]
    if profile_name not in profiles:
        raise ValueError(
            "unknown VTOL dynamics profile %r; choose one of: %s"
            % (profile_name, ", ".join(sorted(profiles)))
        )
    root = ET.parse(sdf_path).getroot()
    if profile_name == STANDARD_PROFILE:
        return ET.tostring(root, encoding="unicode"), {
            "profile": profile_name,
            "source_sdf": sdf_path,
            "modified": False,
        }

    profile = profiles[profile_name]
    model = root.find("model")
    base_link = model.find("link[@name='base_link']") if model is not None else None
    inertial = base_link.find("inertial") if base_link is not None else None
    inertia = inertial.find("inertia") if inertial is not None else None
    if inertial is None or inertia is None:
        raise ValueError("VTOL SDF has no base_link inertial definition")

    base_mass = _positive(profile, "base_mass_kg")
    _set_float(inertial, "mass", base_mass)
    inertia_values = profile.get("base_inertia_kg_m2", {})
    for component in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
        if component not in inertia_values:
            raise ValueError("base_inertia_kg_m2 is missing %s" % component)
        _set_float(inertia, component, inertia_values[component])
    if min(
        float(inertia_values[name]) for name in ("ixx", "iyy", "izz")
    ) <= 0.0:
        raise ValueError("principal inertias must be positive")

    area_scale = _positive(profile, "surface_area_scale")
    air_density = _positive(profile, "air_density_kg_m3")
    lift_slope = _positive(profile, "lift_slope_per_rad")
    lift_plugins = [
        plugin
        for plugin in root.findall(".//plugin")
        if plugin.attrib.get("filename") == "libLiftDragPlugin.so"
    ]
    if not lift_plugins:
        raise ValueError("VTOL SDF contains no LiftDragPlugin")
    for plugin in lift_plugins:
        area = plugin.find("area")
        if area is None:
            raise ValueError("LiftDragPlugin is missing <area>")
        area.text = "%.12g" % (float(area.text) * area_scale)
        _set_float(plugin, "air_density", air_density)
        _set_float(plugin, "cla", lift_slope)

    motor_scale = _positive(profile, "motor_constant_scale")
    rotor_drag_scale = _positive(profile, "rotor_drag_scale")
    rolling_scale = _positive(profile, "rolling_moment_scale")
    motor_plugins = [
        plugin
        for plugin in root.findall(".//plugin")
        if plugin.attrib.get("filename") == "libgazebo_motor_model.so"
    ]
    if len(motor_plugins) != 5:
        raise ValueError("expected five Standard VTOL motor plugins")
    for plugin in motor_plugins:
        for tag, scale in (
            ("motorConstant", motor_scale),
            ("rotorDragCoefficient", rotor_drag_scale),
            ("rollingMomentCoefficient", rolling_scale),
        ):
            element = plugin.find(tag)
            if element is None:
                raise ValueError("motor plugin is missing <%s>" % tag)
            element.text = "%.12g" % (float(element.text) * scale)

    report = {
        "profile": profile_name,
        "source_sdf": sdf_path,
        "modified": True,
        "base_mass_kg": base_mass,
        "surface_area_scale": area_scale,
        "motor_constant_scale": motor_scale,
        "air_density_kg_m3": air_density,
        "lift_slope_per_rad": lift_slope,
        "lift_plugin_count": len(lift_plugins),
        "motor_plugin_count": len(motor_plugins),
    }
    return ET.tostring(root, encoding="unicode"), report

