"""
Reads mdp-greenhouse config files and writes a Gazebo Classic SDF world.

Usage:
  world_generator --config greenhouse_config.yaml --tags tag_locations.json --output world.world
"""

import argparse
import json
import math
from pathlib import Path

import yaml

from mdp_greenhouse_gazebo.apriltag_generator import (
    find_tag_face,
    generate_gazebo_model,
    tag_pose,
    MODEL_PREFIX,
    TAG_FAMILY,
)

DEFAULT_MODELS_DIR = Path("/tmp/apriltag_models")

# Fixed physical height of the flower boxes (metres)
TABLE_HEIGHT_M = 0.190


def _default_config_dir() -> Path:
    try:
        import greenhouse_sim
        return Path(greenhouse_sim.__file__).parent / "configs"
    except ImportError:
        return Path.cwd()


def _wall_model(name: str, cx: float, cy: float, cz: float,
                lx: float, ly: float, lz: float) -> str:
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {cz} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{lx} {ly} {lz}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{lx} {ly} {lz}</size></box></geometry>
          <material>
            <ambient>0.7 0.7 0.7 1</ambient>
            <diffuse>0.7 0.7 0.7 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _table_model(name: str, cx: float, cy: float,
                 sx: float, sy: float) -> str:
    cz = TABLE_HEIGHT_M / 2.0
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {cz} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx} {sy} {TABLE_HEIGHT_M}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {TABLE_HEIGHT_M}</size></box></geometry>
          <material>
            <ambient>0.55 0.35 0.15 1</ambient>
            <diffuse>0.55 0.35 0.15 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _tag_include(tag_id: int, px: float, py: float, pz: float,
                 roll: float, pitch: float, yaw: float) -> str:
    return f"""
    <include>
      <uri>model://{MODEL_PREFIX}_{tag_id}</uri>
      <name>apriltag_{tag_id}</name>
      <pose>{px:.4f} {py:.4f} {pz:.4f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
    </include>"""


def generate_world(config_path: Path, tags_path: Path, output_path: Path,
                   models_dir: Path = DEFAULT_MODELS_DIR,
                   media_dir: Path = None) -> None:
    with open(config_path) as f:
        config = yaml.safe_load(f)

    with open(tags_path) as f:
        tags_data = json.load(f)

    vis = config.get("visualization", {})
    W = float(vis.get("greenhouse_width_m", 7.0))
    H = float(vis.get("greenhouse_height_m", 10.0))

    wall_thickness = 0.1
    wall_height = 3.0
    wall_half_h = wall_height / 2.0

    elements = []

    # Four walls
    elements.append(_wall_model(
        "wall_south",
        cx=W / 2, cy=-wall_thickness / 2, cz=wall_half_h,
        lx=W + wall_thickness, ly=wall_thickness, lz=wall_height,
    ))
    elements.append(_wall_model(
        "wall_north",
        cx=W / 2, cy=H + wall_thickness / 2, cz=wall_half_h,
        lx=W + wall_thickness, ly=wall_thickness, lz=wall_height,
    ))
    elements.append(_wall_model(
        "wall_west",
        cx=-wall_thickness / 2, cy=H / 2, cz=wall_half_h,
        lx=wall_thickness, ly=H, lz=wall_height,
    ))
    elements.append(_wall_model(
        "wall_east",
        cx=W + wall_thickness / 2, cy=H / 2, cz=wall_half_h,
        lx=wall_thickness, ly=H, lz=wall_height,
    ))

    # Table boxes
    tables = tags_data.get("tables", {})
    for raw_name, t in tables.items():
        safe_name = "table_" + raw_name.replace(" ", "_")
        x0, y0, x1, y1 = t["x0"], t["y0"], t["x1"], t["y1"]
        cx = (x0 + x1) / 2.0
        cy = (y0 + y1) / 2.0
        sx = abs(x1 - x0)
        sy = abs(y1 - y0)
        elements.append(_table_model(safe_name, cx, cy, sx, sy))

    # AprilTags
    if media_dir is not None:
        (media_dir / "materials" / "scripts").mkdir(parents=True, exist_ok=True)
        (media_dir / "materials" / "textures").mkdir(parents=True, exist_ok=True)

    raw_tags = tags_data.get("tags", {})
    tag_count = 0
    for tag_id_str, tag_info in raw_tags.items():
        tag_id = int(tag_id_str)
        tx = float(tag_info["x"])
        ty = float(tag_info["y"])

        face_info = find_tag_face(tx, ty, tables)
        if face_info is None:
            print(f"[world_generator] WARNING: no table found for tag {tag_id}, skipping")
            continue

        rotation_deg = float(tag_info.get("rotation_deg", 0))
        generate_gazebo_model(tag_id, models_dir, media_dir=media_dir)
        px, py, pz, roll, pitch, yaw = tag_pose(tx, ty, face_info, rotation_deg)
        elements.append(_tag_include(tag_id, px, py, pz, roll, pitch, yaw))

        rot_str = f" +{rotation_deg:.0f}°" if rotation_deg else ""
        print(f"[world_generator]   tag {tag_id:3d} → {face_info['face_name']} face of "
              f"'{face_info['table_name']}' at ({px:.3f}, {py:.3f}, {pz:.3f}){rot_str}")
        tag_count += 1

    elements_xml = "\n".join(elements)

    world_sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="greenhouse">

    <include>
      <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane</uri>
    </include>

    <include>
      <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sun</uri>
    </include>

    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>

    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <scene>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.53 0.81 0.92 1</background>
      <shadows>0</shadows>
    </scene>
{elements_xml}

  </world>
</sdf>
"""

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w") as f:
        f.write(world_sdf)

    print(f"[world_generator] Written {len(tables)} tables + {tag_count} tags + 4 walls → {output_path}")


def main():
    default_dir = _default_config_dir()

    parser = argparse.ArgumentParser(description="Generate a Gazebo world from mdp-greenhouse config files.")
    parser.add_argument("--config", type=Path, default=default_dir / "greenhouse_config.yaml",
                        help="Path to greenhouse_config.yaml")
    parser.add_argument("--tags", type=Path, default=default_dir / "tag_locations.json",
                        help="Path to tag_locations.json")
    parser.add_argument("--output", type=Path, default=Path("/tmp/greenhouse_generated.world"),
                        help="Output .world file path")
    parser.add_argument("--models-dir", type=Path, default=DEFAULT_MODELS_DIR,
                        help="Directory to write generated Gazebo AprilTag models into")
    args = parser.parse_args()

    generate_world(args.config, args.tags, args.output, args.models_dir)


if __name__ == "__main__":
    main()
