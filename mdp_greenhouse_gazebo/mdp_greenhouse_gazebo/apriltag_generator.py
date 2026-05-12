"""
Generates tag36h11 AprilTag PNG images and Gazebo Classic model directories.

Each model is a 0.10 × 0.10 × 0.001 m flat box with the tag texture applied.
Models are written to a temporary directory and loaded via GAZEBO_MODEL_PATH.
"""

import math
from pathlib import Path


TAG_SIZE_M = 0.10   # physical tag width/height in metres
TAG_THICKNESS_M = 0.001
TAG_FAMILY = "tag36h11"
MODEL_PREFIX = f"apriltag_{TAG_FAMILY}"


def generate_tag_image(tag_id: int, output_path: Path, size_px: int = 512) -> None:
    import cv2
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11)
    marker = cv2.aruco.drawMarker(dictionary, tag_id, size_px)
    # Add a thin white border so the black tag border is clearly visible
    border = size_px // 10
    import numpy as np
    padded = np.full((size_px + 2 * border, size_px + 2 * border), 255, dtype=np.uint8)
    padded[border:border + size_px, border:border + size_px] = marker
    cv2.imwrite(str(output_path), cv2.cvtColor(padded, cv2.COLOR_GRAY2BGR))


def _material_script(tag_id: int, texture_filename: str) -> str:
    mat_name = f"{MODEL_PREFIX}_{tag_id}"
    return f"""material {mat_name}
{{
  technique
  {{
    pass
    {{
      ambient 1 1 1 1
      diffuse 1 1 1 1
      specular 0 0 0 0

      texture_unit
      {{
        texture {texture_filename}
        filtering none
      }}
    }}
  }}
}}
"""


def _model_sdf(tag_id: int) -> str:
    mat_name = f"{MODEL_PREFIX}_{tag_id}"
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{MODEL_PREFIX}_{tag_id}">
    <static>true</static>
    <link name="link">
      <visual name="visual_front">
        <geometry>
          <box><size>{TAG_SIZE_M} {TAG_SIZE_M} {TAG_THICKNESS_M}</size></box>
        </geometry>
        <material>
          <script>
            <uri>model://{MODEL_PREFIX}_{tag_id}/materials/scripts/{mat_name}.material</uri>
            <name>{mat_name}</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def _model_config(tag_id: int) -> str:
    return f"""<?xml version="1.0"?>
<model>
  <name>{MODEL_PREFIX}_{tag_id}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>AprilTag {TAG_FAMILY} ID {tag_id} — 10×10 cm flat marker</description>
</model>
"""


def generate_gazebo_model(tag_id: int, models_dir: Path,
                          media_dir: Path = None) -> Path:
    """
    Write a Gazebo model for one AprilTag into models_dir.

    When media_dir is provided the PNG and .material file are also
    written to <media_dir>/materials/textures/ and
    <media_dir>/materials/scripts/ respectively so that OGRE can
    resolve them via GAZEBO_MEDIA_PATH with file:// URIs.

    Returns the model directory path.
    """
    model_dir = models_dir / f"{MODEL_PREFIX}_{tag_id}"
    scripts_dir = model_dir / "materials" / "scripts"
    textures_dir = model_dir / "materials" / "textures"
    scripts_dir.mkdir(parents=True, exist_ok=True)
    textures_dir.mkdir(parents=True, exist_ok=True)

    mat_name = f"{MODEL_PREFIX}_{tag_id}"
    texture_filename = f"{mat_name}.png"

    generate_tag_image(tag_id, textures_dir / texture_filename)
    # OGRE only searches the scripts dir, so put the texture there too
    generate_tag_image(tag_id, scripts_dir / texture_filename)

    material_text = _material_script(tag_id, texture_filename)
    (scripts_dir / f"{mat_name}.material").write_text(material_text)
    (model_dir / "model.sdf").write_text(_model_sdf(tag_id))
    (model_dir / "model.config").write_text(_model_config(tag_id))

    if media_dir is not None:
        media_scripts_dir = media_dir / "materials" / "scripts"
        media_textures_dir = media_dir / "materials" / "textures"
        media_scripts_dir.mkdir(parents=True, exist_ok=True)
        media_textures_dir.mkdir(parents=True, exist_ok=True)
        import shutil
        shutil.copy2(textures_dir / texture_filename,
                     media_textures_dir / texture_filename)
        (media_scripts_dir / f"{mat_name}.material").write_text(material_text)

    return model_dir


# ---------------------------------------------------------------------------
# Face detection helpers
# ---------------------------------------------------------------------------

def _long_faces(table: dict) -> list[tuple]:
    """
    Return the two long faces of a table as (face_name, coord, normal_x, normal_y).

    face_name : 'east' | 'west' | 'north' | 'south'
    coord     : the fixed coordinate value on that face (x or y)
    normal_x  : outward normal in x (0 or ±1)
    normal_y  : outward normal in y (0 or ±1)
    """
    x0, y0, x1, y1 = table["x0"], table["y0"], table["x1"], table["y1"]
    width = x1 - x0   # extent in x
    height = y1 - y0  # extent in y

    if height >= width:  # long dimension is y → long faces are east and west
        return [
            ("east",  x1, +1, 0),
            ("west",  x0, -1, 0),
        ]
    else:               # long dimension is x → long faces are north and south
        return [
            ("north", y1, 0, +1),
            ("south", y0, 0, -1),
        ]


def find_tag_face(tag_x: float, tag_y: float, tables: dict) -> dict:
    """
    Find the closest long face of any table to the tag position.

    Tie-breaking: when two faces are equidistant, prefer the one whose
    range contains the tag's perpendicular coordinate (i.e. the tag is
    actually on that face, not just near the same x/y value on a different box).

    Returns a dict with keys:
      table_name, face_name, face_coord, normal_x, normal_y, table
    """
    best = None
    min_dist = float("inf")
    best_in_range = False

    for name, t in tables.items():
        for face_name, coord, nx, ny in _long_faces(t):
            dist = abs(tag_x - coord) if nx != 0 else abs(tag_y - coord)

            # Is the tag's other coordinate inside this face's span?
            if nx != 0:
                in_range = t["y0"] <= tag_y <= t["y1"]
            else:
                in_range = t["x0"] <= tag_x <= t["x1"]

            closer = dist < min_dist - 1e-6
            same_dist_better = abs(dist - min_dist) < 1e-6 and in_range and not best_in_range

            if closer or same_dist_better:
                min_dist = dist
                best_in_range = in_range
                best = dict(
                    table_name=name,
                    face_name=face_name,
                    face_coord=coord,
                    normal_x=nx,
                    normal_y=ny,
                    table=t,
                )

    return best


# ---------------------------------------------------------------------------
# Rotation helpers
# ---------------------------------------------------------------------------

def _rpy_to_matrix(roll: float, pitch: float, yaw: float):
    """Build rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll),  math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw),   math.sin(yaw)
    return [
        [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr],
        [sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr],
        [-sp,    cp*sr,              cp*cr],
    ]


def _matmul3(A, B):
    """3×3 matrix multiply (pure Python, no numpy dependency)."""
    return [
        [sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _matrix_to_rpy(R):
    """Extract (roll, pitch, yaw) from R = Rz*Ry*Rx, handling gimbal lock."""
    pitch = math.atan2(-R[2][0], math.sqrt(R[0][0]**2 + R[1][0]**2))
    cp = math.cos(pitch)
    if abs(cp) > 1e-6:
        roll = math.atan2(R[2][1] / cp, R[2][2] / cp)
        yaw  = math.atan2(R[1][0] / cp, R[0][0] / cp)
    else:
        roll = 0.0
        yaw  = math.atan2(R[0][1], R[0][2]) if pitch > 0 else math.atan2(-R[0][1], -R[0][2])
    return roll, pitch, yaw


# Base face RPY: orients the tag's flat face (model XY plane, normal = model +Z)
# outward, with model +Y pointing world +Z (text upright).
_FACE_RPY = {
    "east":  (math.pi / 2, 0.0,  math.pi / 2),
    "west":  (math.pi / 2, 0.0, -math.pi / 2),
    "north": (math.pi / 2, 0.0,  math.pi),
    "south": (math.pi / 2, 0.0,  0.0),
}

TAG_TOP_Z = 0.190      # top of box (matches TABLE_HEIGHT_M)
TAG_HEIGHT = TAG_SIZE_M
TAG_CENTER_Z = TAG_TOP_Z - TAG_HEIGHT / 2  # = 0.140 m
FACE_OFFSET = 0.001    # gap to avoid z-fighting


def _face_rpy_with_extra(face_name: str, rotation_deg: float) -> tuple:
    """
    Compute final (roll, pitch, yaw) for a face with an additional
    in-plane rotation of rotation_deg degrees (CW when looking at the tag).
    Positive = clockwise when facing the tag from outside.
    """
    base_rpy = _FACE_RPY[face_name]
    if rotation_deg == 0:
        return base_rpy
    # R_total = R_face * Rz_local(extra)  — extra rotation around face normal
    # CW when viewed from outside = negative rotation around local Z
    extra_rad = math.radians(-rotation_deg)
    cr, sr = math.cos(extra_rad), math.sin(extra_rad)
    Rz_local = [[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]]
    R_face = _rpy_to_matrix(*base_rpy)
    R_total = _matmul3(R_face, Rz_local)
    return _matrix_to_rpy(R_total)


def tag_pose(tag_x: float, tag_y: float, face_info: dict,
             rotation_deg: float = 0.0) -> tuple:
    """
    Return (px, py, pz, roll, pitch, yaw) for the tag SDF include.
    rotation_deg: clockwise rotation of the tag image when viewed face-on (0/90/180/270).
    """
    nx = face_info["normal_x"]
    ny = face_info["normal_y"]
    coord = face_info["face_coord"]
    face_name = face_info["face_name"]

    if nx != 0:  # east or west face — fix x, use tag's y
        px = coord + nx * FACE_OFFSET
        py = tag_y
    else:        # north or south face — use tag's x, fix y
        px = tag_x
        py = coord + ny * FACE_OFFSET

    pz = TAG_CENTER_Z
    roll, pitch, yaw = _face_rpy_with_extra(face_name, rotation_deg)
    return px, py, pz, roll, pitch, yaw
