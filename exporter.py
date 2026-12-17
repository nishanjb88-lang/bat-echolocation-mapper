"""
Export utilities for saving PNG screenshots, CSV scan logs,
and 3D PLY point clouds from the Bat Echolocation Spatial Mapper.
"""

import csv
from datetime import datetime
import os
from typing import List, Tuple

import pygame

from config import Theme, distance_to_color
from processing import SonarProcessor


def _ensure_dir(base_dir: str, sub: str) -> str:
    path = os.path.join(base_dir, sub)
    os.makedirs(path, exist_ok=True)
    return path


def save_screenshot(surface: pygame.Surface, base_dir: str) -> str:
    folder = _ensure_dir(base_dir, "captures")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    filepath = os.path.join(folder, f"sonar_map_{stamp}.png")
    pygame.image.save(surface, filepath)
    return filepath


def export_csv(processor: SonarProcessor, base_dir: str) -> str:
    folder = _ensure_dir(base_dir, "scans")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    filepath = os.path.join(folder, f"scan_{stamp}.csv")

    points = sorted(processor.points_3d.values(), key=lambda p: (p.tilt, p.pan))
    with open(filepath, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["pan_deg", "tilt_deg", "distance_cm", "x_cm", "y_cm", "z_cm", "hits"])
        for pt in points:
            writer.writerow([
                pt.pan,
                pt.tilt,
                round(pt.distance, 2),
                round(pt.x, 2),
                round(pt.y, 2),
                round(pt.z, 2),
                pt.hits,
            ])
    return filepath


def export_ply(processor: SonarProcessor, theme: Theme, base_dir: str) -> str:
    """
    Export current spatial map as a standard ASCII PLY point cloud
    (openable in MeshLab, Blender, CloudCompare, or Windows 3D Viewer).
    """
    folder = _ensure_dir(base_dir, "exports")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    filepath = os.path.join(folder, f"echomap_{stamp}.ply")

    verts: List[Tuple[float, float, float, int, int, int]] = []
    if processor.has_3d_tilt:
        for pt in processor.points_3d.values():
            r, g, b = distance_to_color(pt.distance, processor.max_range_cm, theme)
            verts.append((pt.x, pt.y, pt.z + 18.0, r, g, b))
    else:
        # Extrude vertical slices so 2D scans also form a 3D wall cloud in PLY viewers
        for pt in processor.get_interpolated_2d():
            r, g, b = distance_to_color(pt.distance, processor.max_range_cm, theme)
            for z in (0.0, 12.0, 24.0, 36.0):
                verts.append((pt.x, pt.y, z, r, g, b))

    with open(filepath, "w", encoding="utf-8") as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(verts)}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        f.write("property uchar red\n")
        f.write("property uchar green\n")
        f.write("property uchar blue\n")
        f.write("end_header\n")
        for x, y, z, r, g, b in verts:
            f.write(f"{x:.2f} {y:.2f} {z:.2f} {r} {g} {b}\n")

    return filepath
