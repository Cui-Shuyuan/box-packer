#!/usr/bin/env python3
import os
import subprocess
from pathlib import Path
root = Path(__file__).resolve().parent.parent
binary = root / ".build-tmp" / ("layout-graph-index-test.exe" if os.name == "nt" else "layout-graph-index-test")
binary.parent.mkdir(exist_ok=True)
subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Wpedantic", "-O2", "-pthread",
                str(root / "tests" / "layout-graph-index.cpp"), "-o", str(binary)],
               check=True)
subprocess.run([str(binary)], check=True)
