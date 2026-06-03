"""inspect_ifc — one-shot diagnostic for the BIM file.

Prints:
  1. Project / storey overview
  2. IfcSlab breakdown (PredefinedType, Name, ObjectType, z range)
       → answers the floor/ceiling split question
  3. IfcWall / IfcWallStandardCase counts (sanity check for L_map)
  4. Other relevant entity counts

Usage:
  cd /home/zyj/bim_ws/bim_offline
  python3 -m bim_offline.inspect_ifc                       # uses configs/bim_paths.yaml
  python3 -m bim_offline.inspect_ifc --ifc /path/to.ifc    # override path
"""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path

import ifcopenshell
import ifcopenshell.geom
import numpy as np
from ifcopenshell.util.element import get_container
from ifcopenshell.util.unit import calculate_unit_scale

from bim_offline.io_utils import load_yaml


def _safe(attr) -> str:
    return str(attr) if attr is not None else "(none)"


def section(title: str) -> None:
    print()
    print("=" * 78)
    print(f"  {title}")
    print("=" * 78)


def inspect_project(model: ifcopenshell.file) -> None:
    section("1. PROJECT / STOREY OVERVIEW")
    unit_scale = calculate_unit_scale(model)
    print(f"unit_scale_to_meters = {unit_scale}")
    print(f"schema               = {model.schema}")

    storeys = sorted(
        model.by_type("IfcBuildingStorey"),
        key=lambda s: float(getattr(s, "Elevation", 0.0) or 0.0),
    )
    print(f"\nIfcBuildingStorey count: {len(storeys)}")
    for i, s in enumerate(storeys):
        elev_m = (float(getattr(s, "Elevation", 0.0) or 0.0)) * unit_scale
        print(f"  [{i}] name={_safe(s.Name):<10s}  elev={elev_m:+.3f} m  guid={s.GlobalId}")


def inspect_slabs(model: ifcopenshell.file) -> None:
    section("2. IfcSlab BREAKDOWN  ← (answers the floor/ceiling split question)")
    slabs = list(model.by_type("IfcSlab"))
    print(f"Total IfcSlab count: {len(slabs)}")
    if not slabs:
        print("  (none — nothing to split)")
        return

    ptype_counter = Counter(getattr(s, "PredefinedType", None) or "(none)" for s in slabs)
    print("\nPredefinedType distribution:")
    for k, v in ptype_counter.most_common():
        print(f"  {k!s:<20s}  {v:>4d}")

    print("\nPer-slab detail (z range from geometry — slow, doing geom load):")
    settings = ifcopenshell.geom.settings()
    settings.set(settings.USE_WORLD_COORDS, True)
    unit_scale = calculate_unit_scale(model)

    print(f"  {'idx':>3s}  {'name':<24s}  {'PType':<14s}  {'ObjectType':<14s}  "
          f"{'z_min':>7s}  {'z_max':>7s}  {'storey':<10s}")
    print("  " + "-" * 95)
    for i, s in enumerate(slabs):
        name = (s.Name or "")[:22]
        ptype = (str(s.PredefinedType) if s.PredefinedType else "(none)")[:12]
        otype = (s.ObjectType or "(none)")[:12]
        container = get_container(s)
        storey_name = getattr(container, "Name", "(none)") if container else "(none)"

        try:
            shape = ifcopenshell.geom.create_shape(settings, s)
            verts = np.asarray(shape.geometry.verts, dtype=float).reshape(-1, 3)
            z_min = verts[:, 2].min()
            z_max = verts[:, 2].max()
            print(f"  {i:>3d}  {name:<24s}  {ptype:<14s}  {otype:<14s}  "
                  f"{z_min:>+7.3f}  {z_max:>+7.3f}  {storey_name:<10s}")
        except Exception as e:
            print(f"  {i:>3d}  {name:<24s}  {ptype:<14s}  {otype:<14s}  "
                  f"  ERR    ERR  {storey_name:<10s}  ({e!s:.40s})")


def inspect_walls(model: ifcopenshell.file) -> None:
    section("3. IfcWall / IfcWallStandardCase COUNTS  (sanity for L_map)")
    walls = model.by_type("IfcWall")
    walls_std = model.by_type("IfcWallStandardCase")
    print(f"IfcWall              : {len(walls)}")
    print(f"IfcWallStandardCase  : {len(walls_std)}")
    print(f"Total unique (by GUID): "
          f"{len({w.GlobalId for w in list(walls) + list(walls_std)})}")

    # storey distribution
    storey_counter: Counter = Counter()
    for w in list(walls) + list(walls_std):
        c = get_container(w)
        storey_counter[getattr(c, "Name", "(none)") if c else "(none)"] += 1
    print("\nBy storey:")
    for k, v in storey_counter.most_common():
        print(f"  {k:<12s}  {v:>4d}")

    # one example axis representation
    print("\nExample IfcWallStandardCase representations (first one):")
    if walls_std:
        w = walls_std[0]
        print(f"  Name = {w.Name!r}  GUID = {w.GlobalId}")
        rep = getattr(w, "Representation", None)
        if rep and getattr(rep, "Representations", None):
            for r in rep.Representations:
                print(f"    Representation: identifier={r.RepresentationIdentifier!r}  "
                      f"type={r.RepresentationType!r}  items={len(r.Items)}")


def inspect_others(model: ifcopenshell.file) -> None:
    section("4. OTHER ENTITY COUNTS")
    for t in [
        "IfcColumn", "IfcDoor", "IfcWindow", "IfcBeam", "IfcCovering",
        "IfcRailing", "IfcOpeningElement", "IfcSpace",
    ]:
        try:
            n = len(model.by_type(t))
        except Exception:
            n = -1
        print(f"  {t:<22s}  {n:>4d}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml",
                        help="bim_paths.yaml to read ifc_path from")
    parser.add_argument("--ifc", default=None, help="Override IFC path")
    parser.add_argument("--skip-slab-geom", action="store_true",
                        help="Skip per-slab geometry loading (faster)")
    args = parser.parse_args()

    if args.ifc:
        ifc_path = Path(args.ifc)
    else:
        cfg = load_yaml(args.config)
        ifc_path = Path(cfg["ifc_path"])

    print(f"Opening: {ifc_path}")
    model = ifcopenshell.open(str(ifc_path))

    inspect_project(model)
    if args.skip_slab_geom:
        # short version: just PredefinedType distribution
        section("2. IfcSlab BREAKDOWN (no geometry, fast)")
        slabs = list(model.by_type("IfcSlab"))
        print(f"Total IfcSlab count: {len(slabs)}")
        for i, s in enumerate(slabs):
            print(f"  [{i}] name={_safe(s.Name):<24s}  "
                  f"PType={_safe(s.PredefinedType):<14s}  "
                  f"ObjectType={_safe(s.ObjectType)}")
    else:
        inspect_slabs(model)
    inspect_walls(model)
    inspect_others(model)
    print()


if __name__ == "__main__":
    main()
