#!/usr/bin/env python3
"""Validate the standard SETI packing input and its source manifest."""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REF = ROOT / "examples" / "seti-reference"


def load(name):
    return json.loads((REF / name).read_text(encoding="utf-8"))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", nargs="?", type=Path, default=ROOT / "bin" / "cavity-packer")
    binary = parser.parse_args().binary.resolve()
    packing = load("packing_input.json")
    manifest = load("part_manifest.json")
    try:
        import jsonschema
        schema = json.loads((ROOT / "schemas" / "packing-input.schema.json").read_text(encoding="utf-8"))
        jsonschema.validate(packing, schema)
    except ImportError:
        pass
    assert packing["schema"] == "cavity-packer-packing-input/v1", packing["schema"]
    assert manifest["schema"] == "cavity-packer-part-manifest/v1", manifest["schema"]
    assert packing["units"] == "mm" and manifest["units"] == "mm"
    assert packing["game"] == manifest["game"] == "SETI"
    assert len(packing["parts"]) == 38, len(packing["parts"])
    assert len(manifest["parts"]) == 38, len(manifest["parts"])

    part_ids = [p["id"] for p in packing["parts"]]
    manifest_ids = [p["id"] for p in manifest["parts"]]
    assert len(part_ids) == len(set(part_ids)), "duplicate packing-unit id"
    assert set(part_ids) == set(manifest_ids), (set(part_ids) ^ set(manifest_ids))
    assert not manifest.get("missing_sources"), manifest.get("missing_sources")
    for p in manifest["parts"]:
        g = p.get("geometry") or {}
        if g.get("type"):
            assert g.get("dimensions_mm") and len(g["dimensions_mm"].get("bbox_mm", [])) == 3, p
        for version in g.get("versions", []):
            assert version.get("dimensions_mm"), (p["id"], version)

    roles = {}
    phases = {}
    for p in packing["parts"]:
        roles[p["role"]] = roles.get(p["role"], 0) + 1
        phases[p["phase"]] = phases.get(p["phase"], 0) + 1
        assert p["quantity"] >= 1, p
        assert "simplify" in p and "mode" in p["simplify"], p
        if "geometry" in p:
            assert p["geometry"]["type"] in ("box", "polygon_extrusion"), p
        if "versions" in p:
            assert p["versions"], p
            for version in p["versions"]:
                assert version["geometry"]["type"] in ("box", "polygon_extrusion"), version
        elif "geometry" not in p:
            raise AssertionError("part has neither geometry nor versions: " + p["id"])
    assert roles.get("container") == 20, roles
    assert roles.get("adjustable_container") == 1, roles
    assert roles.get("board", 0) + roles.get("flat_component", 0) == 16, roles
    assert roles.get("loose_component") == 1, roles
    assert phases == {"fixed_box": 20, "public_board": 17, "adjustable_box": 1}, phases

    source_root = Path(packing["source_root"])
    if source_root.is_dir():
        for p in manifest["parts"]:
            src = p.get("source") or {"type": "primitive"}
            if src["type"] in ("scad", "mesh"):
                assert src.get("file"), p
                target = source_root / src["file"]
                assert target.is_file(), (p["id"], target)
                assert target.suffix.lower() == (".scad" if src["type"] == "scad" else ".stl"), (p["id"], target)
            if p.get("geometry", {}).get("versions"):
                for version in p["geometry"]["versions"]:
                    vs = version.get("source")
                    if vs and vs.get("type") in ("scad", "mesh"):
                        assert (source_root / vs["file"]).is_file(), (p["id"], version["id"], vs["file"])

        print(json.dumps({
            "parts": len(part_ids),
            "roles": roles,
            "phases": phases,
            "source_root": str(source_root),
            "sources_checked": source_root.is_dir(),
        }, indent=2))


if __name__ == "__main__":
    main()
