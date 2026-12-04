"""Bridge literal SCAD plates and referenced STL bounds to the face-tiling solver."""

import argparse
import itertools
import json
import math
import re
import struct
from collections import Counter
from pathlib import Path


MODULE = re.compile(
    r"module\s+(B\d+)\s*\(\s*\)\s*\{\s*linear_extrude\(\s*([\d.eE+-]+)\s*\)\s*polygon\(\s*"
)
IMPORT = re.compile(r'import\(\s*"([^"]+)"\s*\)')
COLOR = ("#477393", "#d99541", "#448b74", "#95648f", "#c45d51", "#8c9850")


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8")


def read_modules(path):
    text = path.read_text(encoding="utf-8-sig")
    modules = {}
    decoder = json.JSONDecoder()
    for match in MODULE.finditer(text):
        name, height = match.groups()
        points, end = decoder.raw_decode(text, match.end())
        separator = re.match(r"\s*,\s*", text[end:])
        if name in modules or separator is None:
            raise ValueError(f"Expected one explicit polygon path list in {name}")
        paths, end = decoder.raw_decode(text, end + separator.end())
        if not re.match(r"\s*\)\s*;\s*\}", text[end:]):
            raise ValueError(f"Unexpected continuation of {name}")
        if not paths or any(len(ring) < 3 for ring in paths):
            raise ValueError(f"Invalid polygon paths in {name}")
        if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError(f"Invalid polygon coordinates in {name}")
        if (not math.isfinite(float(height)) or float(height) <= 0 or
            any(not isinstance(i, int) or not 0 <= i < len(points) for ring in paths for i in ring)):
            raise ValueError(f"Invalid thickness or polygon index in {name}")
        modules[name] = (float(height), [[points[i] for i in path] for path in paths])
    if not modules:
        raise ValueError("No literal SCAD plate modules found")
    return modules


def stl_bounds(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if count and len(data) == 84 + count * 50:
        records = struct.iter_unpack("<12fH", memoryview(data)[84:])
        vertices = (record[i:i + 3] for record in records for i in (3, 6, 9))
    else:
        ascii_vertices = re.findall(rb"^\s*vertex\s+(\S+)\s+(\S+)\s+(\S+)", data, re.M | re.I)
        vertices = (tuple(float(v) for v in row) for row in ascii_vertices)
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for point in vertices:
        if not all(math.isfinite(v) for v in point):
            raise ValueError(f"Nonfinite STL vertex in {path}")
        lo = [min(x, y) for x, y in zip(lo, point)]
        hi = [max(x, y) for x, y in zip(hi, point)]
    if not all(b > a and math.isfinite(b - a) for a, b in zip(lo, hi)):
        raise ValueError(f"Missing or degenerate STL bounds in {path}")
    return lo, hi


def extract(args):
    assembly = args.assembly.read_text(encoding="utf-8-sig")
    modules = read_modules(args.profiles)
    present = re.findall(r"\b(B\d+)\s*\(\s*\)\s*;", assembly)
    names = args.modules or present
    if not names or len(names) != len(set(names)) or set(names) - set(present):
        raise ValueError("Select unique plate modules referenced by the assembly")
    source_boards = []
    if args.board_names:
        source_boards = json.loads(args.board_names.read_text(encoding="utf8"))["boards"]

    parts = []
    literal_groups = {}
    for name in names:
        height, rings = modules[name]
        label = source_boards[int(name[1:])]["key"] if source_boards else name
        signature = (label, height, tuple(tuple(map(tuple, ring)) for ring in rings))
        part = literal_groups.get(signature)
        if part is None:
            ox = min(x for x, _ in rings[0])
            oy = min(y for _, y in rings[0])
            local = [[[x - ox, y - oy] for x, y in ring] for ring in rings]
            part = {"id": f"{label}-{name}" if source_boards else name, "phase": "public_board",
                    "quantity": 0, "allow_flip": True, "scad_modules": [],
                    "geometry": {"type": "polygon_extrusion", "outer": local[0],
                                 "holes": local[1:], "height_mm": height}}
            parts.append(part)
            literal_groups[signature] = part
        part["quantity"] += 1
        part["scad_modules"].append(name)

    imports = []
    for number, line in enumerate(assembly.splitlines(), 1):
        match = IMPORT.search(line)
        if not match:
            continue
        source = args.assembly.parent / match.group(1)
        label = line.partition("//")[2].strip() or source.stem
        row = {"line": number, "label": label, "path": source.as_posix(), "exists": source.is_file()}
        if args.include_import_bounds:
            lo, hi = stl_bounds(source)
            size = [b - a for a, b in zip(lo, hi)]
            row["aabb_size_mm"] = size
            parts.append({"id": f"mesh-{number}-{label}", "phase": "fixed_box", "quantity": 1,
                          "geometry": {"type": "box", "size_mm": size}, "scad_mesh": source.as_posix(),
                          "scad_mesh_bounds_mm": [lo, hi]})
        imports.append(row)

    raw = {"box": {"inner_size_mm": args.room, "max_lid_mm": args.lid}, "parts": parts,
           "search": {"allow_layers": True, "min_contact_faces": 3, "contact_tol_mm": 2,
                      "min_down_face_area_mm2": 100, "min_support_overlap_ratio": .1,
                      "rank_wide_side_contacts": True, "max_anchor_faces_per_part": 6,
                      "first_solution_only": True, "fitted_contact_bands": True,
                      "rectangular_cavity_filter": True, "geometric_packing": True,
                      "batch_by_part": True, "nominal_three_contacts": True},
           "source": {"assembly": args.assembly.as_posix(), "profiles": args.profiles.as_posix(),
                      "placements_seeded": False, "literal_plate_instances": len(names),
                      "import_instances_as_bounds": len(imports) if args.include_import_bounds else 0,
                      "source_imports": imports}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, raw)
    print(json.dumps({"plates": len(names), "imports_as_bounds": raw["source"]["import_instances_as_bounds"],
                      "types": len(parts), "instances": sum(p["quantity"] for p in parts)}))


def normalized_rings(geometry):
    rings = []
    for ring in [geometry["outer"], *geometry["holes"]]:
        kept = []
        for point in ring:
            if not kept or math.dist(kept[-1], point) > 1e-8:
                kept.append(point)
        if len(kept) > 1 and math.dist(kept[0], kept[-1]) <= 1e-8:
            kept.pop()
        while len(kept) >= 3:
            clean = []
            for i, (x, y) in enumerate(kept):
                a, b = kept[i - 1], kept[(i + 1) % len(kept)]
                ux, uy, vx, vy = x - a[0], y - a[1], b[0] - x, b[1] - y
                if abs(ux * vy - uy * vx) > 1e-9 or ux * vx + uy * vy < 0:
                    clean.append((x, y))
            if len(clean) < 3 or len(clean) == len(kept):
                break
            kept = clean
        if rings and len(kept) < 3:
            continue
        area = sum(x * kept[(i + 1) % len(kept)][1] - y * kept[(i + 1) % len(kept)][0]
                   for i, (x, y) in enumerate(kept))
        if (area > 0) != (not rings):
            kept.reverse()
        rings.append(kept)
    ox = min(x for ring in rings for x, _ in ring)
    oy = min(y for ring in rings for _, y in ring)
    return [[(x - ox, y - oy) for x, y in ring] for ring in rings]


def forms(part, problem):
    geometry = part["geometry"]
    if geometry["type"] == "box":
        height_limit = problem["box"]["inner_size_mm"][2] + problem["box"]["max_lid_mm"]
        min_area = problem["search"]["min_down_face_area_mm2"]
        for x, y, z in sorted(set(itertools.permutations(geometry["size_mm"]))):
            if x <= y and z <= height_limit + 1e-7 and x * y > min_area:
                yield z, [[(0, 0), (x, 0), (x, y), (0, y)]], (x, y, z)
    else:
        rings = normalized_rings(geometry)
        yield geometry["height_mm"], rings, None
        if part["allow_flip"]:
            yield geometry["height_mm"], [[(-x, y) for x, y in reversed(ring)] for ring in rings], None


def recover_pose(tile, part, problem):
    target = [tile["outer_mm"], *tile.get("holes_mm", [])]
    for index, (h, shape, dimensions) in enumerate(forms(part, problem)):
        if (abs(h - tile["height_mm"]) > 1e-7 or len(shape[0]) != len(target[0]) or
            sorted(map(len, shape[1:])) != sorted(map(len, target[1:]))):
            continue
        x, y = shape[0][0]
        i = max(range(1, len(shape[0])), key=lambda j: math.dist(shape[0][j], (x, y)))
        dx, dy = shape[0][i][0] - x, shape[0][i][1] - y
        for offset, (u, v) in enumerate(target[0]):
            q, r = target[0][(offset + i) % len(target[0])]
            px, py = q - u, r - v
            if abs(math.hypot(dx, dy) - math.hypot(px, py)) > 1e-6:
                continue
            angle = math.atan2(dx * py - dy * px, dx * px + dy * py)
            c, s = math.cos(angle), math.sin(angle)
            origin = (u - c * x + s * y, v - s * x - c * y, tile["z_mm"])

            def transformed(ring):
                return [(c * a - s * b + origin[0], s * a + c * b + origin[1]) for a, b in ring]

            def matches(ring, other, start):
                return all(math.dist(point, other[(j + start) % len(ring)]) <= 1e-6
                           for j, point in enumerate(ring))

            if not matches(transformed(shape[0]), target[0], offset):
                continue
            unpaired = target[1:]
            for ring in map(transformed, shape[1:]):
                match = next((j for j, other in enumerate(unpaired) if len(ring) == len(other) and
                              any(math.dist(ring[0], start) <= 1e-6 and matches(ring, other, k)
                                  for k, start in enumerate(other))), None)
                if match is None:
                    break
                unpaired.pop(match)
            if not unpaired:
                return {"type_id": part["id"], "form_index": index, "rotation_deg": math.degrees(angle),
                        "position_mm": origin}, dimensions, c, s
    raise ValueError(f"Could not match {part['id']} to a rigid placement of its input geometry")


def mesh_matrix(part, placement, dimensions, c, s):
    bounds = part.get("scad_mesh_bounds_mm") or stl_bounds(Path(part["scad_mesh"]))
    lo, hi = bounds
    size = [b - a for a, b in zip(lo, hi)]
    axes = next(order for order in itertools.permutations(range(3))
                if all(abs(size[axis] - dimensions[i]) < 1e-7 for i, axis in enumerate(order)))
    sign = (-1) ** sum(a > b for i, a in enumerate(axes) for b in axes[i + 1:])
    rotation = [[0., 0., 0.] for _ in range(3)]
    rotation[0][axes[0]], rotation[0][axes[1]] = c, -s
    rotation[1][axes[0]], rotation[1][axes[1]] = s, c
    rotation[2][axes[2]] = sign
    anchor = lo.copy()
    if sign < 0:
        anchor[axes[2]] = hi[axes[2]]
    return [[*row, value - sum(coefficient * point for coefficient, point in zip(row, anchor))]
            for row, value in zip(rotation, placement["position_mm"])] + [[0, 0, 0, 1]]


def export(args):
    problem = json.loads(args.input.read_text(encoding="utf8"))
    result = json.loads(args.result.read_text(encoding="utf8"))
    complete = bool(result["solutions"])
    tiles = min(result["solutions"], key=lambda layout: max(p["z_mm"] + p["height_mm"] for p in layout)) \
        if complete else result["deepest_partial"]
    available = Counter({part["id"]: part["quantity"] for part in problem["parts"]})
    by_id = {part["id"]: part for part in problem["parts"]}
    placed = Counter(tile["type_id"] for tile in tiles)
    if placed - available or (complete and placed != available):
        raise ValueError("Placement counts differ from the search input")
    length, depth, height = problem["box"]["inner_size_mm"]
    top = max(tile["z_mm"] + tile["height_mm"] for tile in tiles)
    lines = [f"// {'Complete layout' if complete else 'Partial layout'} from search, {len(tiles)}/{available.total()} pieces.",
             "// Mesh placements are found using enclosing boxes. ShowMesh=false displays those bounds.",
             f"// Total height {top:.6f} mm, lid lift {max(0., top - height):.6f} mm.",
             "ShowBox = true;", "ShowMesh = true;",
             f"if (ShowBox) %color([0.28,0.49,0.64,0.22]) difference() {{",
             f"  translate([-.7,-.7,-.7]) cube([{length + 1.4},{depth + 1.4},{height + .7}]);",
             f"  cube([{length},{depth},{height + 1}]);", "}"]
    placements = []
    for index, tile in enumerate(tiles):
        rings = [tile["outer_mm"], *tile.get("holes_mm", [])]
        points, paths = [], []
        z, h = tile["z_mm"], tile["height_mm"]
        if z < -1e-7 or z + h > height + problem["box"]["max_lid_mm"] + 1e-7:
            raise ValueError("A result is outside the vertical search bounds")
        for ring in rings:
            paths.append(list(range(len(points), len(points) + len(ring))))
            points.extend(ring)
        if any(x < -1e-7 or x > length + 1e-7 or y < -1e-7 or y > depth + 1e-7 for x, y in points):
            raise ValueError("A result is outside the horizontal search bounds")
        part = by_id[tile["type_id"]]
        pose, dimensions, c, s = recover_pose(tile, part, problem)
        placements.append(pose)
        label = tile["type_id"].replace("\n", " ").replace("\r", " ")
        lines.append(f"// {label}")
        color = f'color("{COLOR[index % len(COLOR)]}")'
        envelope = f"{color} translate([0,0,{z}]) linear_extrude({h}) polygon({json.dumps(points)},{json.dumps(paths)});"
        if "scad_mesh" in part:
            matrix = mesh_matrix(part, pose, dimensions, c, s)
            lines.append(f"if (ShowMesh) {color} multmatrix({json.dumps(matrix)}) import({json.dumps(part['scad_mesh'], ensure_ascii=False)});")
            lines.append(f"else {envelope}")
        else:
            lines.append(envelope)
    args.output.write_text("\n".join(lines) + "\n", encoding="utf8")
    if args.poses:
        write_json(args.poses, {"schema": "face-layout-poses/v1", "placements": placements})
    if args.verify_input:
        write_json(args.verify_input, {**problem, "parts": [{**by_id[name], "quantity": count}
                                                             for name, count in placed.items()]})
    print(json.dumps({"complete": complete, "pieces": len(tiles), "total_height_mm": top,
                      "lid_lift_mm": max(0., top - height)}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    load = commands.add_parser("extract")
    load.add_argument("--assembly", required=True, type=Path)
    load.add_argument("--profiles", required=True, type=Path)
    load.add_argument("--board-names", type=Path)
    load.add_argument("--room", nargs=3, type=float, required=True)
    load.add_argument("--lid", type=float, default=0.)
    load.add_argument("--modules", nargs="+")
    load.add_argument("--include-import-bounds", action="store_true")
    load.add_argument("--output", required=True, type=Path)
    load.set_defaults(func=extract)
    draw = commands.add_parser("export")
    draw.add_argument("--input", required=True, type=Path)
    draw.add_argument("--result", required=True, type=Path)
    draw.add_argument("--output", required=True, type=Path)
    draw.add_argument("--poses", type=Path)
    draw.add_argument("--verify-input", type=Path)
    draw.set_defaults(func=export)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
