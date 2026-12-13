#!/usr/bin/env python3
"""Preprocessing-only regression: mesh box -> box, polyline outline -> line/arc."""
import argparse
import json
import math
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2), encoding="utf-8")


def quad_grid(vertices, faces, p00, p10, p11, p01, n, indent=0.0):
    base = len(vertices)
    for i in range(n + 1):
        for j in range(n + 1):
            iu = i / n
            iv = j / n
            # p00/p10 are one grid direction; p01/p11 the other.
            x = (1-iu)*(1-iv)*p00[0] + (1-iu)*iv*p01[0] + iu*(1-iv)*p10[0] + iu*iv*p11[0]
            y = (1-iu)*(1-iv)*p00[1] + (1-iu)*iv*p01[1] + iu*(1-iv)*p10[1] + iu*iv*p11[1]
            z = (1-iu)*(1-iv)*p00[2] + (1-iu)*iv*p01[2] + iu*(1-iv)*p10[2] + iu*iv*p11[2]
            if indent > 0 and 0 < i < n and 0 < j < n:
                z -= indent
            vertices.append([x, y, z])
    for i in range(n):
        for j in range(n):
            a = base + i * (n + 1) + j
            b = base + (i + 1) * (n + 1) + j
            c = base + (i + 1) * (n + 1) + j + 1
            d = base + i * (n + 1) + j + 1
            faces.append([a, b, c])
            faces.append([a, c, d])


def box_mesh(w, h, d, n=4):
    vertices = []
    faces = []
    # Outward-facing quads. The ordering is corrected by the signed-volume check.
    quad_grid(vertices, faces, [0,0,0], [w,0,0], [w,h,0], [0,h,0], n)       # bottom
    quad_grid(vertices, faces, [0,0,d], [w,0,d], [w,h,d], [0,h,d], n, indent=0.3)  # top with engraved detail
    quad_grid(vertices, faces, [0,0,0], [w,0,0], [w,0,d], [0,0,d], n)       # front
    quad_grid(vertices, faces, [0,h,0], [w,h,0], [w,h,d], [0,h,d], n)       # back
    quad_grid(vertices, faces, [0,0,0], [0,h,0], [0,h,d], [0,0,d], n)       # left
    quad_grid(vertices, faces, [w,0,0], [w,h,0], [w,h,d], [w,0,d], n)       # right
    # Make every triangle wind outward from the box centre. This keeps the
    # synthetic mesh closed and gives an exact signed volume for validation.
    center = [w/2, h/2, d/2]
    for f in faces:
        a, b, c = (vertices[i] for i in f)
        u = [b[i]-a[i] for i in range(3)]
        v = [c[i]-a[i] for i in range(3)]
        n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
        mid = [(a[i]+b[i]+c[i])/3-center[i] for i in range(3)]
        if sum(n[i]*mid[i] for i in range(3)) < 0:
            f[1], f[2] = f[2], f[1]
    return {"type": "mesh", "vertices": vertices, "triangles": faces}


def rounded_rect(w=80, h=50, r=10, arc_samples=12, edge_samples=5):
    pts = []
    def arc(cx, cy, a0, a1, count):
        for i in range(count + 1):
            a = math.radians(a0 + (a1 - a0) * i / count)
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a)])
    def edge(p0, p1, count):
        for i in range(1, count + 1):
            t = i / count
            pts.append([p0[0] + (p1[0]-p0[0])*t, p0[1] + (p1[1]-p0[1])*t])
    # Start at bottom-left arc end; avoid duplicate final point.
    arc(r, r, -90, 0, arc_samples)
    edge([w-r,0], [w-r,0], 1) if False else None
    edge([w-r,0], [w,h-r], edge_samples) if False else None
    # bottom straight
    edge([r,0], [w-r,0], edge_samples)
    # bottom-right arc
    arc(w-r, r, -90, 0, arc_samples)
    # right straight
    edge([w,r], [w,h-r], edge_samples)
    # top-right arc
    arc(w-r, h-r, 0, 90, arc_samples)
    # top straight
    edge([w-r,h], [r,h], edge_samples)
    # top-left arc
    arc(r, h-r, 90, 180, arc_samples)
    # left straight
    edge([r,h-r], [r,r], edge_samples)
    # bottom-left arc excluding the final duplicate of the first point
    arc(r, r, 180, 270, arc_samples)
    pts.pop()
    return pts


def run_preprocess(binary, raw, reference, outdir, tolerance=0.10):
    write_json(outdir / "raw.json", raw)
    write_json(outdir / "reference.json", reference)
    cmd = [str(binary), "--preprocess", "--input", str(outdir / "raw.json"),
           "--output", str(outdir / "result"),
           "--preprocess-reference", str(outdir / "reference.json"),
           "--preprocess-tolerance", str(tolerance)]
    completed = subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=30)
    assert "preprocess_parts=" in completed.stdout
    generated = json.loads((outdir / "result" / "preprocessed_input.json").read_text(encoding="utf-8"))
    report = json.loads((outdir / "result" / "preprocess_report.json").read_text(encoding="utf-8"))
    return generated, report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path, default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as tmp:
        tmp = Path(tmp)

        # 1. A complex triangulated box must become one semantic six-face box.
        mesh = box_mesh(40, 30, 20)
        raw_box = {
            "input_version": "preprocess-mesh-box-test",
            "box": {"inner_size_mm": [100, 80, 40], "max_lid_mm": 5},
            "search": {},
            "parts": [{
                "id": "engraved-box",
                "quantity": 1,
                "geometry": mesh,
            }],
        }
        reference_box = {
            "input_version": "current-box-input",
            "box": {"inner_size_mm": [100, 80, 40], "max_lid_mm": 5},
            "search": {},
            "parts": [{
                "id": "engraved-box",
                "quantity": 1,
                "geometry": {"type": "box", "size_mm": [40, 30, 20]},
            }],
        }
        generated, report = run_preprocess(binary, raw_box, reference_box, tmp / "box")
        box = generated["parts"][0]["geometry"]
        assert box["type"] == "box", box
        assert all(abs(a-b) < 1e-9 for a, b in zip(box["size_mm"], [40, 30, 20])), box
        part = report["parts"][0]["geometry"]
        assert part["source_triangles"] > 12, part
        assert part["semantic_faces_after"] == 6, part
        assert part["accepted_as_box"], part
        assert report["summary"]["max_box_dimension_diff_mm"] < 1e-9, report["summary"]

        # 2. A dense rounded-rectangle polyline must become lines + arcs.
        outline = rounded_rect()
        raw_board = {
            "input_version": "preprocess-rounded-board-test",
            "box": {"inner_size_mm": [120, 90, 20], "max_lid_mm": 5},
            "search": {},
            "parts": [{
                "id": "rounded-board",
                "quantity": 1,
                "geometry": {"type": "polygon_extrusion", "height_mm": 3, "outer": outline},
            }],
        }
        reference_board = json.loads(json.dumps(raw_board))
        generated, report = run_preprocess(binary, raw_board, reference_board,
                                           tmp / "board", tolerance=0.08)
        geom = generated["parts"][0]["geometry"]
        geom_report = report["parts"][0]["geometry"]
        board_summary = report["summary"]
        assert geom["type"] == "polygon_extrusion", geom
        assert geom_report["arc_features"] >= 4, geom_report
        assert geom_report["line_features"] >= 4, geom_report
        assert geom_report["max_curve_fit_error_mm"] <= 0.08 + 1e-6, geom_report
        assert geom_report["max_source_to_fitted_deviation_mm"] <= 0.12, geom_report
        assert report["summary"]["max_polygon_bbox_diff_mm"] <= 0.08, report["summary"]
        # Fitted line/arc representation should reduce the primitive count
        # substantially for a densely sampled rounded board.
        assert geom_report["primitive_reduction"] > 3.0, geom_report

        # 3. Compare preprocessing of current examples against the current input.
        examples = [
            ROOT / "examples" / "small_demo.json",
            ROOT / "examples" / "refactor-generic-mixed" / "input.json",
            ROOT / "examples" / "tangram_square.json",
        ]
        rows = []
        for index, path in enumerate(examples):
            raw = json.loads(path.read_text(encoding="utf-8"))
            generated, report = run_preprocess(binary, raw, raw, tmp / f"example-{index}",
                                               tolerance=0.08)
            summary = report["summary"]
            assert summary["unsupported_parts"] == 0, summary
            assert summary["max_box_dimension_diff_mm"] < 1e-9, summary
            assert summary["max_polygon_bbox_diff_mm"] < 1e-5, summary
            rows.append({
                "case": path.stem,
                "parts": summary["parts"],
                "boxes": summary["boxes"],
                "polygons": summary["polygon_extrusions"],
                "features": summary["output_features"],
                "max_fit_error_mm": summary["max_curve_fit_error_mm"],
                "max_box_diff_mm": summary["max_box_dimension_diff_mm"],
                "max_polygon_bbox_diff_mm": summary["max_polygon_bbox_diff_mm"],
                "max_polygon_area_diff_mm2": summary["max_polygon_area_diff_mm2"],
            })

        print(json.dumps({
            "mesh_box": {
                "input_triangles": part["source_triangles"],
                "output_type": box["type"],
                "output_size_mm": box["size_mm"],
                "semantic_faces": part["semantic_faces_after"],
                "volume_fill_ratio": part["volume_fill_ratio"],
                "box_dimension_diff_mm": report["summary"]["max_box_dimension_diff_mm"],
            },
            "rounded_board": {
                "input_vertices": geom_report["original_vertices"],
                "line_features": geom_report["line_features"],
                "arc_features": geom_report["arc_features"],
                "primitive_reduction": geom_report["primitive_reduction"],
                "max_fit_error_mm": geom_report["max_curve_fit_error_mm"],
                "max_source_to_fitted_deviation_mm": geom_report["max_source_to_fitted_deviation_mm"],
                "bbox_diff_vs_current_input_mm": board_summary["max_polygon_bbox_diff_mm"],
                "area_diff_vs_current_input_mm2": board_summary["max_polygon_area_diff_mm2"],
            },
            "current_examples": rows,
        }, indent=2))


if __name__ == "__main__":
    main()
