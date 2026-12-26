#!/usr/bin/env python3
import os
import subprocess
from pathlib import Path
root = Path(__file__).resolve().parent.parent
binary = root / ".build-tmp" / ("curve-geometry-test.exe" if os.name == "nt" else "curve-geometry-test")
binary.parent.mkdir(exist_ok=True)
subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Wpedantic", "-O2",
                str(root / "tests" / "curve-geometry.cpp"),
                "-o", str(binary)], check=True)
subprocess.run([str(binary)], check=True)
