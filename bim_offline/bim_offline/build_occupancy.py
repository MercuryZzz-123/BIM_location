"""build_occupancy — build G_occ and R_map from IFC.

Outputs:
  output/G_occ.npy
  output/G_occ_meta.json
  output/R_map.json

G_occ follows INTERFACES.md §2:
  [H, W] uint8, 0=free / 1=occupied / 255=unknown

R_map follows INTERFACES.md §3:
  rooms: id / polygon_xy / centroid / area_m2
  doors: id / xy / connects
"""

from __future__ import annotations

import argparse
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import ifcopenshell
import ifcopenshell.geom
import numpy as np
from ifcopenshell.util.element import get_container
from ifcopenshell.util.unit import calculate_unit_scale
from PIL import Image, ImageDraw
from shapely.geometry import GeometryCollection, LineString, MultiPoint, MultiPolygon, Point, Polygon
from shapely.ops import unary_union

from . import io_utils


@dataclass
class GeometryCache:
    settings: ifcopenshell.geom.settings
    unit_scale: float

    def __post_init__(self) -> None:
        self._cache: dict[str, dict[str, np.ndarray] | None] = {}

    def get(self, element) -> dict[str, np.ndarray] | None:
        guid = getattr(element, "GlobalId", None)
        if not guid:
            return None
        if guid in self._cache:
            return self._cache[guid]

        try:
            shape = ifcopenshell.geom.create_shape(self.settings, element)
            vertices = np.asarray(shape.geometry.verts, dtype=np.float64).reshape(-1, 3)
            faces = np.asarray(shape.geometry.faces, dtype=np.int64).reshape(-1, 3)
        except Exception:
            self._cache[guid] = None
            return None

        if len(vertices) == 0 or len(faces) == 0:
            self._cache[guid] = None
            return None

        data = {
            "vertices": vertices_to_meters(vertices, self.unit_scale),
            "faces": faces,
        }
        self._cache[guid] = data
        return data


def round_float(value: float, digits: int = 6) -> float:
    return round(float(value), digits)


def vertices_to_meters(vertices: np.ndarray, unit_scale: float) -> np.ndarray:
    """ifcopenshell returns this IFC in meters; scale only if values look like mm."""
    if vertices.size == 0:
        return vertices.astype(np.float64)
    span = float(np.max(np.ptp(vertices, axis=0)))
    if span > 500.0:
        return vertices.astype(np.float64) * unit_scale
    return vertices.astype(np.float64)


def make_geom_settings() -> ifcopenshell.geom.settings:
    settings = ifcopenshell.geom.settings()
    settings.set(settings.USE_WORLD_COORDS, True)
    settings.set(settings.WELD_VERTICES, True)
    settings.set(settings.DISABLE_OPENING_SUBTRACTIONS, False)
    return settings


def unique_elements(model: ifcopenshell.file, type_names: Sequence[str]) -> list:
    elements: dict[str, ifcopenshell.entity_instance] = {}
    for type_name in type_names:
        for element in model.by_type(type_name):
            guid = getattr(element, "GlobalId", None)
            if guid:
                elements.setdefault(guid, element)
    return list(elements.values())


def storey_elevation_m(storey, unit_scale: float) -> float:
    elevation = getattr(storey, "Elevation", None)
    return 0.0 if elevation is None else float(elevation) * unit_scale


def sorted_storeys(model: ifcopenshell.file, unit_scale: float) -> list:
    return sorted(
        model.by_type("IfcBuildingStorey"),
        key=lambda s: (storey_elevation_m(s, unit_scale), getattr(s, "Name", "")),
    )


def select_storey(storeys: Sequence, selector: str | None):
    if not storeys:
        raise ValueError("No IfcBuildingStorey found in IFC.")
    if selector is None:
        return storeys[0]

    for storey in storeys:
        if selector in {getattr(storey, "Name", None), getattr(storey, "GlobalId", None)}:
            return storey

    if selector.isdigit():
        index = int(selector)
        if 0 <= index < len(storeys):
            return storeys[index]

    raise ValueError(f"Storey selector {selector!r} did not match any IfcBuildingStorey.")


def storey_z_range_m(storeys: Sequence, selected_storey, unit_scale: float) -> tuple[float, float]:
    ordered = list(storeys)
    selected_idx = ordered.index(selected_storey)
    z0 = storey_elevation_m(selected_storey, unit_scale)
    if selected_idx + 1 < len(ordered):
        z1 = storey_elevation_m(ordered[selected_idx + 1], unit_scale)
    else:
        z1 = z0 + 5.0
    if z1 <= z0 + 0.5:
        z1 = z0 + 5.0
    return z0 - 0.2, z1 - 0.05


def element_in_storey(element, selected_storey, z_range: tuple[float, float], cache: GeometryCache) -> bool:
    container = get_container(element)
    if container is not None and getattr(container, "GlobalId", None) == getattr(selected_storey, "GlobalId", None):
        return True
    if container is not None and container.is_a("IfcBuildingStorey"):
        return False

    geometry = cache.get(element)
    if geometry is None:
        return False
    z = geometry["vertices"][:, 2]
    return bool(float(z.max()) >= z_range[0] and float(z.min()) <= z_range[1])


def normalize_vector_2d(vector: Sequence[float]) -> np.ndarray:
    arr = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(arr))
    if norm < 1e-9:
        return np.array([1.0, 0.0], dtype=np.float64)
    return arr / norm


def geometry_to_polygons(geometry) -> list[Polygon]:
    if geometry.is_empty:
        return []
    if isinstance(geometry, Polygon):
        return [geometry]
    if isinstance(geometry, MultiPolygon):
        return [poly for poly in geometry.geoms if not poly.is_empty]
    if isinstance(geometry, GeometryCollection):
        polygons: list[Polygon] = []
        for geom in geometry.geoms:
            polygons.extend(geometry_to_polygons(geom))
        return polygons
    return []


def clean_geometry(geometry):
    if geometry.is_empty:
        return geometry
    try:
        return geometry.buffer(0)
    except Exception:
        return geometry


def largest_polygon(geometry) -> Polygon:
    polygons = geometry_to_polygons(geometry)
    if not polygons:
        return Polygon()
    return max(polygons, key=lambda poly: poly.area)


def extract_polygon_from_mesh(vertices: np.ndarray, faces: np.ndarray) -> Polygon:
    triangles: list[Polygon] = []
    for face in faces:
        triangle = Polygon(vertices[face, :2])
        if triangle.area > 1e-8:
            triangles.append(triangle)
    if triangles:
        return largest_polygon(clean_geometry(unary_union(triangles)))
    if len(vertices) >= 3:
        hull = MultiPoint(vertices[:, :2]).convex_hull
        if isinstance(hull, Polygon):
            return hull
    return Polygon()


def oriented_frame(points_xy: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    center = points_xy.mean(axis=0)
    centered = points_xy - center
    if len(points_xy) < 2:
        return center, np.array([1.0, 0.0]), np.array([0.0, 1.0])

    covariance = np.cov(centered.T)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    order = np.argsort(eigenvalues)[::-1]
    major = normalize_vector_2d(eigenvectors[:, order[0]])
    minor = normalize_vector_2d(eigenvectors[:, order[1]])

    if major[0] < 0.0 or (abs(major[0]) < 1e-9 and major[1] < 0.0):
        major *= -1.0
    if float(np.cross(np.append(major, 0.0), np.append(minor, 0.0))[2]) < 0.0:
        minor *= -1.0
    return center, major, minor


def oriented_rectangle(points_xy: np.ndarray) -> dict[str, object]:
    center, major, minor = oriented_frame(points_xy)
    centered = points_xy - center
    major_coords = centered @ major
    minor_coords = centered @ minor
    min_major, max_major = float(major_coords.min()), float(major_coords.max())
    min_minor, max_minor = float(minor_coords.min()), float(minor_coords.max())

    corners = []
    for major_value, minor_value in (
        (min_major, min_minor),
        (max_major, min_minor),
        (max_major, max_minor),
        (min_major, max_minor),
    ):
        corners.append(center + major * major_value + minor * minor_value)

    centerline = [
        center + major * min_major + minor * ((min_minor + max_minor) * 0.5),
        center + major * max_major + minor * ((min_minor + max_minor) * 0.5),
    ]
    return {
        "center": center,
        "major_axis": major,
        "minor_axis": minor,
        "length": max_major - min_major,
        "width": max_minor - min_minor,
        "polygon": Polygon(corners),
        "centerline": centerline,
    }


def build_wall_record(element, geometry: dict[str, np.ndarray], floor_id: str) -> dict | None:
    vertices = geometry["vertices"]
    frame = oriented_rectangle(vertices[:, :2])
    height = float(vertices[:, 2].max() - vertices[:, 2].min())
    if float(frame["length"]) < 0.1 or float(frame["width"]) < 0.03 or height < 0.2:
        return None
    return {
        "ifc_guid": element.GlobalId,
        "floor_id": floor_id,
        "centerline_2d": [np.asarray(p, dtype=np.float64) for p in frame["centerline"]],
        "normal_2d": np.asarray(frame["minor_axis"], dtype=np.float64),
        "thickness_m": float(frame["width"]),
        "height_m": height,
        "_polygon": frame["polygon"],
    }


def build_column_record(element, geometry: dict[str, np.ndarray], floor_id: str) -> dict | None:
    vertices = geometry["vertices"]
    if len(vertices) < 4:
        return None
    footprint = largest_polygon(MultiPoint(vertices[:, :2]).convex_hull)
    height = float(vertices[:, 2].max() - vertices[:, 2].min())
    if footprint.is_empty or footprint.area < 0.01 or height < 0.2:
        return None
    return {"ifc_guid": element.GlobalId, "floor_id": floor_id, "_polygon": footprint}


def build_floor_record(element, geometry: dict[str, np.ndarray], floor_id: str) -> dict | None:
    polygon = extract_polygon_from_mesh(geometry["vertices"], geometry["faces"])
    if polygon.is_empty or polygon.area < 1.0:
        return None
    return {"ifc_guid": element.GlobalId, "floor_id": floor_id, "_polygon": polygon}


def door_host_wall(door) -> tuple[object | None, object | None]:
    fills = getattr(door, "FillsVoids", None) or []
    if not fills:
        return None, None
    opening = fills[0].RelatingOpeningElement
    voids = getattr(opening, "VoidsElements", None) or []
    if not voids:
        return None, opening
    return voids[0].RelatingBuildingElement, opening


def build_door_record(
    element,
    geometry: dict[str, np.ndarray],
    cache: GeometryCache,
    wall_by_guid: dict[str, dict],
    floor_id: str,
) -> dict | None:
    host_wall, opening = door_host_wall(element)
    host_guid = getattr(host_wall, "GlobalId", None)
    host_record = wall_by_guid.get(host_guid) if host_guid else None
    vertices = geometry["vertices"]

    if opening is not None:
        opening_geometry = cache.get(opening)
        if opening_geometry is not None:
            vertices = opening_geometry["vertices"]

    center_xy = vertices[:, :2].mean(axis=0)
    height = getattr(element, "OverallHeight", None)
    width = getattr(element, "OverallWidth", None)
    height_m = float(height) * cache.unit_scale if height is not None else float(vertices[:, 2].max() - vertices[:, 2].min())

    if host_record is not None:
        centerline = host_record["centerline_2d"]
        wall_direction = normalize_vector_2d(np.asarray(centerline[1]) - np.asarray(centerline[0]))
        wall_normal = normalize_vector_2d(host_record["normal_2d"])
        width_m = float(width) * cache.unit_scale if width is not None else 0.9
        passage_depth = max(float(host_record["thickness_m"]) + 0.2, 0.4)
    else:
        frame = oriented_rectangle(vertices[:, :2])
        wall_direction = np.asarray(frame["major_axis"], dtype=np.float64)
        wall_normal = np.asarray(frame["minor_axis"], dtype=np.float64)
        width_m = float(width) * cache.unit_scale if width is not None else max(float(frame["length"]), float(frame["width"]))
        passage_depth = max(float(frame["width"]) + 0.2, 0.4)

    opening_line = [
        center_xy - wall_direction * (width_m * 0.5),
        center_xy + wall_direction * (width_m * 0.5),
    ]
    cutout_polygon = LineString(opening_line).buffer(
        passage_depth * 0.5,
        cap_style=2,
        join_style=2,
    )
    return {
        "ifc_guid": element.GlobalId,
        "floor_id": floor_id,
        "xy": center_xy,
        "width_m": width_m,
        "height_m": height_m,
        "_direction_vec": wall_normal,
        "_cutout_polygon": cutout_polygon,
    }


def coords_from_polygon(polygon: Polygon) -> list[list[float]]:
    return [[round_float(x), round_float(y)] for x, y in polygon.exterior.coords]


def polygon_aspect_ratio(polygon: Polygon) -> float:
    if polygon.is_empty or polygon.area <= 0.0:
        return 1.0
    rectangle = polygon.minimum_rotated_rectangle
    coords = list(rectangle.exterior.coords)
    lengths = [math.dist(a, b) for a, b in zip(coords, coords[1:]) if math.dist(a, b) > 1e-6]
    if not lengths:
        return 1.0
    return max(lengths) / max(min(lengths), 1e-6)


def derive_rooms_from_geometry(base_geometry, occupied_geometry, min_area_m2: float) -> list[dict]:
    if base_geometry.is_empty:
        return []
    free_geometry = clean_geometry(base_geometry.difference(occupied_geometry))
    if not free_geometry.is_empty:
        free_geometry = clean_geometry(free_geometry.buffer(-0.03, join_style=2).buffer(0.03, join_style=2))

    polygons = [
        poly for poly in geometry_to_polygons(free_geometry)
        if poly.area >= min_area_m2
    ]
    polygons.sort(key=lambda poly: poly.area, reverse=True)

    rooms: list[dict] = []
    for idx, polygon in enumerate(polygons):
        centroid = polygon.centroid
        room_type = "corridor" if polygon_aspect_ratio(polygon) >= 3.5 and polygon.area >= 10.0 else "room"
        rooms.append(
            {
                "id": idx,
                "polygon_xy": coords_from_polygon(polygon),
                "centroid": [round_float(centroid.x), round_float(centroid.y)],
                "area_m2": round_float(polygon.area),
                "room_type": room_type,
                "_polygon": polygon,
            }
        )
    return rooms


def assign_door_rooms(doors: list[dict], rooms: list[dict], search_radius_m: float) -> list[dict]:
    r_map_doors: list[dict] = []
    for idx, door in enumerate(doors):
        xy = np.asarray(door["xy"], dtype=np.float64)
        direction = normalize_vector_2d(door["_direction_vec"])
        sample_offset = max(float(door["width_m"]) * 0.3, 0.45)
        candidate_points = [
            Point(xy),
            Point(xy + direction * sample_offset),
            Point(xy - direction * sample_offset),
        ]

        candidates: list[tuple[int, float]] = []
        for room in rooms:
            polygon = room["_polygon"].buffer(0.05)
            distances = [polygon.distance(point) for point in candidate_points]
            contains = any(polygon.contains(point) for point in candidate_points)
            distance = min(distances)
            if contains or distance <= search_radius_m:
                candidates.append((int(room["id"]), float(distance)))

        candidates.sort(key=lambda item: item[1])
        connects: list[int] = []
        for room_id, _ in candidates:
            if room_id not in connects:
                connects.append(room_id)
            if len(connects) == 2:
                break

        r_map_doors.append(
            {
                "id": idx,
                "xy": [round_float(xy[0]), round_float(xy[1])],
                "connects": connects,
            }
        )
    return r_map_doors


def geometry_bounds(geometries: Iterable[Polygon], margin_m: float) -> tuple[float, float, float, float]:
    polygons = [poly for poly in geometries if poly is not None and not poly.is_empty]
    if not polygons:
        return 0.0, 0.0, 1.0, 1.0
    min_x, min_y, max_x, max_y = unary_union(polygons).bounds
    return min_x - margin_m, min_y - margin_m, max_x + margin_m, max_y + margin_m


def polygon_to_pixels(
    polygon: Polygon,
    origin: tuple[float, float],
    resolution_m: float,
    image_height: int,
) -> list[tuple[int, int]]:
    coordinates: list[tuple[int, int]] = []
    for x, y in polygon.exterior.coords:
        pixel_x = int(round((x - origin[0]) / resolution_m))
        pixel_y = image_height - 1 - int(round((y - origin[1]) / resolution_m))
        coordinates.append((pixel_x, pixel_y))
    return coordinates


def draw_geometry(
    draw: ImageDraw.ImageDraw,
    geometry,
    fill_value: int,
    origin: tuple[float, float],
    resolution_m: float,
    image_height: int,
) -> None:
    for polygon in geometry_to_polygons(geometry):
        draw.polygon(polygon_to_pixels(polygon, origin, resolution_m, image_height), fill=fill_value)
        for hole in polygon.interiors:
            hole_polygon = Polygon(hole.coords)
            draw.polygon(polygon_to_pixels(hole_polygon, origin, resolution_m, image_height), fill=0)


def rasterize_occupancy(
    base_geometry,
    occupied_geometry,
    *,
    resolution_m: float,
    margin_m: float,
    base_buffer_m: float,
    occupied_buffer_m: float,
) -> io_utils.GOcc:
    min_x, min_y, max_x, max_y = geometry_bounds(geometry_to_polygons(base_geometry), margin_m)
    width = max(int(math.ceil((max_x - min_x) / resolution_m)) + 1, 2)
    height = max(int(math.ceil((max_y - min_y) / resolution_m)) + 1, 2)

    base_to_draw = base_geometry
    if base_buffer_m > 0.0 and not base_geometry.is_empty:
        base_to_draw = clean_geometry(base_geometry.buffer(base_buffer_m, join_style=2))

    occupied_to_draw = occupied_geometry
    if occupied_buffer_m > 0.0 and not occupied_geometry.is_empty:
        occupied_to_draw = clean_geometry(occupied_geometry.buffer(occupied_buffer_m, join_style=2))

    base_mask = Image.new("L", (width, height), 0)
    occupied_mask = Image.new("L", (width, height), 0)
    draw_geometry(ImageDraw.Draw(base_mask), base_to_draw, 1, (min_x, min_y), resolution_m, height)
    draw_geometry(ImageDraw.Draw(occupied_mask), occupied_to_draw, 1, (min_x, min_y), resolution_m, height)

    base_pixels = np.asarray(base_mask, dtype=np.uint8)
    occupied_pixels = np.asarray(occupied_mask, dtype=np.uint8)
    grid = np.full((height, width), 255, dtype=np.uint8)
    grid[base_pixels == 1] = 0
    grid[occupied_pixels == 1] = 1
    return io_utils.GOcc(
        grid=grid,
        origin=np.asarray([min_x, min_y], dtype=np.float64),
        resolution=float(resolution_m),
    )


def connected_components(mask: np.ndarray) -> tuple[np.ndarray, list[int]]:
    labels = np.zeros(mask.shape, dtype=np.int32)
    sizes: list[int] = []
    current = 0
    height, width = mask.shape
    for row in range(height):
        for col in range(width):
            if not mask[row, col] or labels[row, col] != 0:
                continue
            current += 1
            queue: deque[tuple[int, int]] = deque([(row, col)])
            labels[row, col] = current
            size = 0
            while queue:
                r, c = queue.popleft()
                size += 1
                for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                    if 0 <= nr < height and 0 <= nc < width and mask[nr, nc] and labels[nr, nc] == 0:
                        labels[nr, nc] = current
                        queue.append((nr, nc))
            sizes.append(size)
    return labels, sizes


def build_products(model: ifcopenshell.file, paths: dict, cfg: dict) -> tuple[io_utils.GOcc, dict, dict]:
    unit_scale = calculate_unit_scale(model)
    storeys = sorted_storeys(model, unit_scale)
    selected_storey = select_storey(storeys, paths.get("storey_selector"))
    z_range = storey_z_range_m(storeys, selected_storey, unit_scale)
    floor_id = getattr(selected_storey, "GlobalId", "storey_001")

    cache = GeometryCache(make_geom_settings(), unit_scale)

    walls: list[dict] = []
    wall_by_guid: dict[str, dict] = {}
    for element in unique_elements(model, ["IfcWall", "IfcWallStandardCase"]):
        if not element_in_storey(element, selected_storey, z_range, cache):
            continue
        geometry = cache.get(element)
        if geometry is None:
            continue
        record = build_wall_record(element, geometry, floor_id)
        if record is None:
            continue
        walls.append(record)
        wall_by_guid[element.GlobalId] = record

    columns: list[dict] = []
    for element in unique_elements(model, ["IfcColumn"]):
        if not element_in_storey(element, selected_storey, z_range, cache):
            continue
        geometry = cache.get(element)
        if geometry is None:
            continue
        record = build_column_record(element, geometry, floor_id)
        if record is not None:
            columns.append(record)

    floors: list[dict] = []
    for element in unique_elements(model, ["IfcSlab"]):
        if not element_in_storey(element, selected_storey, z_range, cache):
            continue
        geometry = cache.get(element)
        if geometry is None:
            continue
        record = build_floor_record(element, geometry, floor_id)
        if record is not None:
            floors.append(record)

    doors: list[dict] = []
    for element in unique_elements(model, ["IfcDoor"]):
        if not element_in_storey(element, selected_storey, z_range, cache):
            continue
        geometry = cache.get(element)
        if geometry is None:
            continue
        record = build_door_record(element, geometry, cache, wall_by_guid, floor_id)
        if record is not None:
            doors.append(record)

    wall_polygons = [wall["_polygon"] for wall in walls]
    column_polygons = [column["_polygon"] for column in columns]
    floor_polygons = [floor["_polygon"] for floor in floors]
    door_cutouts = [door["_cutout_polygon"] for door in doors]

    if floor_polygons:
        base_geometry = clean_geometry(unary_union(floor_polygons))
    else:
        base_geometry = clean_geometry(unary_union(wall_polygons).buffer(1.0))
    structural_occupied = clean_geometry(unary_union(wall_polygons + column_polygons))
    navigable_occupied = structural_occupied
    if door_cutouts:
        navigable_occupied = clean_geometry(structural_occupied.difference(unary_union(door_cutouts)))

    g_occ = rasterize_occupancy(
        base_geometry,
        navigable_occupied,
        resolution_m=float(cfg["g_occ"]["resolution"]),
        margin_m=float(cfg["g_occ"]["margin_m"]),
        base_buffer_m=float(cfg["g_occ"].get("base_raster_buffer_m", 0.0)),
        occupied_buffer_m=float(cfg["g_occ"].get("occupied_raster_buffer_m", 0.0)),
    )

    rooms = derive_rooms_from_geometry(
        base_geometry,
        structural_occupied,
        min_area_m2=float(cfg["r_map"]["min_room_area_m2"]),
    )
    r_map = {
        "rooms": [
            {
                "id": int(room["id"]),
                "polygon_xy": room["polygon_xy"],
                "centroid": room["centroid"],
                "area_m2": room["area_m2"],
            }
            for room in rooms
        ],
        "doors": assign_door_rooms(
            doors,
            rooms,
            search_radius_m=float(cfg["r_map"]["door_search_radius_m"]),
        ),
    }

    labels, sizes = connected_components(g_occ.grid == 0)
    _ = labels
    free_components = int(len(sizes))
    largest_free_component_cells = int(max(sizes) if sizes else 0)

    meta = {
        "source_ifc": str(paths["ifc_path"]),
        "storey_name": getattr(selected_storey, "Name", None),
        "storey_ifc_guid": getattr(selected_storey, "GlobalId", None),
        "storey_z_range_m": [round_float(z_range[0]), round_float(z_range[1])],
        "unit_scale_to_meters": round_float(unit_scale),
        "walls": int(len(walls)),
        "columns": int(len(columns)),
        "floors": int(len(floors)),
        "doors": int(len(doors)),
        "rooms": int(len(rooms)),
        "resolution": float(g_occ.resolution),
        "origin": [round_float(v) for v in g_occ.origin],
        "shape": [int(v) for v in g_occ.grid.shape],
        "occupied_ratio": float((g_occ.grid == 1).mean()),
        "unknown_ratio": float((g_occ.grid == 255).mean()),
        "free_components": free_components,
        "largest_free_component_cells": largest_free_component_cells,
        "base_raster_buffer_m": float(cfg["g_occ"].get("base_raster_buffer_m", 0.0)),
        "occupied_raster_buffer_m": float(cfg["g_occ"].get("occupied_raster_buffer_m", 0.0)),
    }
    return g_occ, r_map, meta


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    extraction = io_utils.load_yaml(args.extraction)
    model = ifcopenshell.open(paths["ifc_path"])
    g_occ, r_map, meta = build_products(model, paths, extraction)

    out_dir = Path(paths["output_dir"])
    g_occ_path = out_dir / "G_occ.npy"
    g_occ_meta_path = out_dir / "G_occ_meta.json"
    r_map_path = out_dir / "R_map.json"
    io_utils.save_g_occ(g_occ_path, g_occ_meta_path, g_occ)
    io_utils.save_json(r_map_path, r_map)
    io_utils.save_json(out_dir / "G_occ_build_manifest.json", meta)

    print(f"G_occ: shape={g_occ.grid.shape} -> {g_occ_path}")
    print(f"  resolution={g_occ.resolution:.3f} origin={meta['origin']}")
    print(f"  occupied_ratio={meta['occupied_ratio']:.4f} unknown_ratio={meta['unknown_ratio']:.4f}")
    print(f"  free_components={meta['free_components']} largest_free_cells={meta['largest_free_component_cells']}")
    print(f"R_map: rooms={len(r_map['rooms'])} doors={len(r_map['doors'])} -> {r_map_path}")


if __name__ == "__main__":
    main()
