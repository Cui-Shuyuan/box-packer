#!/usr/bin/env python3
"""Verify that the default search writes a self-contained directly-openable SCAD scene."""
import argparse
import json
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def check_scad(path: Path):
    assert path.is_file(), f"missing {path}"
    text = path.read_text(encoding="utf-8")
    assert len(text) > 200, (path, len(text))
    assert "include <" not in text, f"{path} still depends on an external SCAD include"
    assert "cube(" in text or "polygon(" in text, f"{path} has no inline geometry"
    assert "SHOW_SOLUTION" in text or "Show =" in text, f"{path} has no preview selector"
    return text


def run(binary: Path, source: Path, outdir: Path, extra=()):
    command = [str(binary), "--input", str(source), "--output", str(outdir),
               "--threads", "1", "--time", "2", *extra]
    completed = subprocess.run(command, check=True, capture_output=True, text=True,
                               timeout=30)
    assert "scad=" in completed.stdout, completed.stdout
    result_scad = outdir / "result.scad"
    preview_scad = outdir / "preview.scad"
    check_scad(result_scad)
    check_scad(preview_scad)
    result = json.loads((outdir / "result.json").read_text(encoding="utf-8"))
    assert result["schema"] == "cavity-packer-result/v1", result.get("schema")
    assert "search_status" in result, result.keys()
    solutions = result["solutions"]
    assert solutions, result["search_status"]
    heights = [solution["total_height_mm"] for solution in solutions]
    assert all(heights[i] < heights[i - 1] + 1e-9
               for i in range(1, len(heights))), heights
    assert result["solution_policy"].startswith("retain the first complete layout")
    assert result["best_total_height_mm"] <= heights[0] + 1e-9
    assert result["best_lid_height_mm"] <= 1e-9, result["best_lid_height_mm"]
    assert result["search_status"] == "zero_lid_solution_reached", result["search_status"]
    summary = result["summary"]
    assert summary["engine"] == "beam"
    assert summary["best_solution_id"] == result["best_solution_id"]
    assert summary["height_mm"] == min(heights) and summary["lid_lift_mm"] == 0
    assert 0 <= summary["first_solution_sec"] <= summary["elapsed_sec"]
    assert f"SHOW_SOLUTION = {result['best_solution_id']};" in check_scad(result_scad)
    assert preview_scad.read_bytes() == result_scad.read_bytes()
    return result_scad


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path,
                        default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    with tempfile.TemporaryDirectory(dir=ROOT / ".build-tmp") as tmp:
        tmp = Path(tmp)
        check_scad(run(binary, ROOT / "examples" / "small_demo.json",
                       tmp / "standard"))
        check_scad(run(binary, ROOT / "examples" / "small_demo.json", tmp / "resumed",
                       ("--resume", str(tmp / "standard" / "checkpoint.json"))))

        openscad = shutil.which("openscad")
        if openscad:
            completed = subprocess.run(
                [openscad, "-o", str(tmp / "check.stl"), str(tmp / "standard" / "result.scad")],
                capture_output=True, text=True, timeout=60)
            assert completed.returncode == 0, completed.stderr
            assert (tmp / "check.stl").stat().st_size > 0

        outdir = tmp / "standard"
        command = [str(binary), "--input", str(ROOT / "examples" / "small_demo.json"),
                   "--output", str(outdir), "--threads", "1", "--no-checkpoint"]
        failed = subprocess.run([*command, "--resume", str(tmp / "missing")], capture_output=True)
        assert failed.returncode != 0 and (outdir / "error.json").exists()
        disabled = subprocess.run([*command, "--no-scad"], check=True, capture_output=True,
                                  text=True, timeout=30)
        assert "scad=" not in disabled.stdout
        for name in ("error.json", "preview.scad", "result.scad"):
            assert not (outdir / name).exists(), name

        layered = {
            "box": {"inner_size_mm": [20, 10, 15]},
            "search": {"allow_layers": True, "first_solution_only": False},
            "parts": [{"id": "block", "quantity": 2, "phase": "public_board",
                       "geometry": {"type": "box", "size_mm": [10, 10, 10]}}],
        }
        source = tmp / "blocks.json"
        source.write_text(json.dumps(layered), encoding="utf-8")
        command = [str(binary), "--input", str(source), "--output", str(outdir),
                   "--threads", "1", "--time", "2", "--no-checkpoint"]
        subprocess.run(command, check=True, capture_output=True, timeout=10)
        result = json.loads((outdir / "result.json").read_text(encoding="utf-8"))
        heights = result["solution_heights_mm"]
        assert set(heights) == {10, 20}, heights
        best = heights.index(min(heights)) + 1
        assert result["summary"]["best_solution_id"] == best
        assert check_scad(outdir / "result.scad").startswith(f"Show = {best};")
        layered["search"]["produce_scad"] = False
        source.write_text(json.dumps(layered), encoding="utf-8")
        disabled = subprocess.run(command, check=True, capture_output=True, text=True, timeout=10)
        assert "scad=" not in disabled.stdout
        assert not (outdir / "preview.scad").exists() and not (outdir / "result.scad").exists()

        print(json.dumps({
            "standard": "result.scad self-contained",
            "layered": "lowest layout selected, output directory reused",
            "openscad_cli_checked": bool(openscad),
        }, indent=2))


if __name__ == "__main__":
    main()
