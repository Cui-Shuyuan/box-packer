#!/usr/bin/env python3
import subprocess
from pathlib import Path
root=Path(__file__).resolve().parent.parent
binary=root/".build-tmp"/"height-interval-test"
binary.parent.mkdir(exist_ok=True)
subprocess.run(["g++","-std=c++20","-O2",str(root/"tests"/"height-interval.cpp"),"-o",str(binary)],check=True)
subprocess.run([str(binary)],check=True)
