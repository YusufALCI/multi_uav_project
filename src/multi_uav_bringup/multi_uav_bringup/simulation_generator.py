import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def load_config(config_path):
    with open(config_path, "r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    if not isinstance(config, dict):
        raise ValueError("Simulation configuration must be a YAML mapping.")

    return config


def get_required(parent, path):
    element = parent.find(path)

    if element is None:
        raise ValueError(f"Required SDF element not found: {path}")

    return element


def generate_world(
    config_path,
    output_path,
    uav_count=None,
    world_template_path=None,
    model_template_path=None,
):
    config = load_config(config_path)

    simulation = config["simulation"]
    uav_config = config["uav"]

    count = int(
        uav_count if uav_count is not None else uav_config["count"]
    )

    if not 1 <= count <= 255:
        raise ValueError("UAV count must be between 1 and 255.")

    world_template = (
        Path(world_template_path)
        if world_template_path is not None
        else PACKAGE_ROOT / "templates/world/multi_uav.sdf"
    )

    model_template = (
        Path(model_template_path)
        if model_template_path is not None
        else PACKAGE_ROOT / "templates/models/iris_with_gimbal.sdf"
    )

    world_tree = ET.parse(world_template)
    model_tree = ET.parse(model_template)

    world_root = world_tree.getroot()
    world = get_required(world_root, "world")
    model_template_root = model_tree.getroot()
    model_element = get_required(model_template_root, "model")

    if world.get("name") != simulation["world_name"]:
        raise ValueError("World name does not match the template.")

    # Remove existing UAV includes, preserving runway and other entities.
    for include in list(world.findall("include")):
        uri = include.findtext("uri", "")

        if uri.startswith("model://iris_with_gimbal"):
            world.remove(include)

    position = uav_config["start_position"]
    fdm = uav_config["fdm"]
    mavlink = uav_config["mavlink"]

    used_names = set()
    used_fdm_ports = set()
    used_mavlink_ports = set()
    generated = []

    for index in range(count):
        uav_id = index + 1
        model_name = f"uav{uav_id}"

        gazebo_port = (
            int(fdm["gazebo_port_base"])
            + index * int(fdm["port_step"])
        )
        sitl_port = (
            int(fdm["sitl_port_base"])
            + index * int(fdm["port_step"])
        )
        mavlink_port = (
            int(mavlink["port_base"])
            + index * int(mavlink["port_step"])
        )
        system_id = int(mavlink["system_id_base"]) + index

        if model_name in used_names:
            raise ValueError(f"Duplicate model name: {model_name}")

        if gazebo_port == sitl_port:
            raise ValueError(f"FDM ports collide for {model_name}")

        if gazebo_port in used_fdm_ports or sitl_port in used_fdm_ports:
            raise ValueError(f"Duplicate FDM port for {model_name}")

        if gazebo_port == mavlink_port or sitl_port == mavlink_port:
            raise ValueError(f"FDM/MAVLink port collision for {model_name}")

        if mavlink_port in used_mavlink_ports:
            raise ValueError(f"Duplicate MAVLink port: {mavlink_port}")

        if not 1 <= system_id <= 255:
            raise ValueError(f"Invalid SYSID for {model_name}: {system_id}")

        used_names.add(model_name)
        used_fdm_ports.update((gazebo_port, sitl_port))
        used_mavlink_ports.add(mavlink_port)

        model = copy.deepcopy(model_element)
        model.set("name", model_name)

        # Add a pose to the root model, not to the nested gimbal.
        pose = ET.Element("pose", {"degrees": "true"})
        pose.text = (
            f"{float(position['x']):g} "
            f"{float(position['y']) + index * float(position['spacing_y']):g} "
            f"{float(position['z']):g} "
            f"{float(position['roll']):g} "
            f"{float(position['pitch']):g} "
            f"{float(position['yaw']):g}"
        )
        model.insert(0, pose)

        # Isolate gimbal command topics per UAV model.
        for topic_tag in ("cmd_topic", "topic"):
            for elem in model.iter(topic_tag):
                if elem.text and elem.text.strip().startswith("/gimbal/"):
                    elem.text = f"/{model_name}{elem.text.strip()}"

        plugin = None

        for candidate in model.findall("plugin"):
            if candidate.get("name") == "ArduPilotPlugin":
                plugin = candidate
                break

        if plugin is None:
            raise ValueError(f"ArduPilotPlugin not found in {model_name}")

        get_required(plugin, "fdm_addr").text = str(fdm["address"])
        get_required(plugin, "fdm_port_in").text = str(gazebo_port)

        # fdm_port_out is deprecated in the Gazebo plugin.
        # The plugin automatically detects the SITL sender endpoint.

        world.append(model)

        generated.append({
            "name": model_name,
            "x": float(position["x"]),
            "y": float(position["y"]) + index * float(position["spacing_y"]),
            "z": float(position["z"]),
            "gazebo_port": gazebo_port,
            "sitl_port": sitl_port,
            "system_id": system_id,
            "mavlink_port": mavlink_port,
        })

    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    ET.indent(world_tree, space="  ")
    world_tree.write(
        output_path,
        encoding="UTF-8",
        xml_declaration=True
    )

    print(f"\nGenerated world: {output_path}")
    print(f"World name: {simulation['world_name']}")
    print(f"UAV count: {count}\n")

    for item in generated:
        print(
            f"{item['name']}: "
            f"position=({item['x']}, {item['y']}, {item['z']}), "
            f"FDM Gazebo={item['gazebo_port']}, "
            f"SITL in/out={item['sitl_port']}/{item['gazebo_port']}, "
            f"SYSID={item['system_id']}, "
            f"MAVLink={item['mavlink_port']}"
        )


def main():
    parser = argparse.ArgumentParser(
        description="Generate a multi-UAV Gazebo SDF world."
    )

    parser.add_argument(
        "--config",
        default=str(PACKAGE_ROOT / "config/simulation.yaml")
    )

    parser.add_argument(
        "--output",
        default="~/Desktop/MultiUAV/generated/multi_uav.sdf"
    )
    parser.add_argument(
        "--uav-count",
        type=int,
        default=None,
        help="Override the UAV count from the YAML configuration.",
    )
    parser.add_argument(
        "--world-template",
        default=None,
        help="Path to the Gazebo world template.",
    )
    parser.add_argument(
        "--model-template",
        default=None,
        help="Path to the UAV model template.",
    )

    args = parser.parse_args()

    generate_world(
        args.config,
        args.output,
        args.uav_count,
        args.world_template,
        args.model_template,
    )


if __name__ == "__main__":
    main()
