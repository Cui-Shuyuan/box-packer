#!/usr/bin/env python3
"""Repeatable local CI matrix for the no-fit layout gate.

The script has two layers:

* unit: build the main binaries, build the compact GPU gate, and run the
  focused GateOptions/backend/localization/filter regressions plus --selftest;
* gate: run the six manually-established gate scenarios, persist every result,
  compare stable fields against the checked-in run baselines, and enforce the
  scenario-specific invariants that a generic JSON comparison cannot express.

It is intentionally a local runner: no CI service is assumed.  On WSL it can
invoke Windows PowerShell/cmd.exe and the MSYS2 UCRT64 compiler directly.
Every command gets its own output directory and process-local environment;
no environment variable is mutated in the parent Python process.
"""

from __future__ import annotations

import argparse
import copy
import datetime as _dt
import json
import os
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
BUILD_TMP = ROOT / ".build-tmp"
BIN = ROOT / "bin"
COMPACT_EXE = BUILD_TMP / "face-nofit-layout-compact.exe"
MSYS_GXX = Path("/mnt/d/msys64/ucrt64/bin/g++.exe")

PROBLEM = "runs/seti-scad-direct-20261128-221805/full/input.json"
CHECKPOINT = "runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin"
SHADER = "tests/face-nofit-roots-compact-gpu.hlsl"

DEFAULT_BASELINES = {
    "full": "runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/result.json",
    "4samples": "runs/seti-nofit-check-gpu-arrangement-refactor-final-4samples-20261130-004100/result.json",
    "cache_off": "runs/seti-nofit-check-gpu-arrangement-refactor-final-cache-off-20261130-004200/result.json",
    "warm": "runs/seti-nofit-check-gpu-arrangement-refactor-final-warm-20261130-004300/result.json",
    "config_smoke": "runs/seti-nofit-check-gpu-arrangement-refactor-final-config-smoke-20261130-004400/result.json",
    "budget": "runs/seti-nofit-check-gpu-arrangement-refactor-final-budget-20261130-004500/result.json",
}

GATE_ENV_NAMES = (
    "NOFIT_COMPONENT_DIAG",
    "NOFIT_DISABLE_VERIFY_POOL",
    "NOFIT_READBACK_GROUP",
    "NOFIT_ENABLE_SMALL_BATCH_FAST_PATH",
    "NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE",
    "NOFIT_CAVITY_CACHE_WARM_PROBE",
)

COMPILE_FLAGS = ["-std=c++20", "-O3", "-DNDEBUG", "-pthread", "-static", "-march=native", "-flto"]


@dataclass
class ScenarioResult:
    name: str
    kind: str
    status: str = "PASS"
    result_path: str | None = None
    stdout_path: str | None = None
    stderr_path: str | None = None
    duration_sec: float = 0.0
    exit_code: int | None = None
    last_exit_code: int | None = None
    command: list[str] = field(default_factory=list)
    commands: list[dict[str, Any]] = field(default_factory=list)
    environment: dict[str, str] = field(default_factory=dict)
    compare_exit_code: int | None = None
    checks: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    metadata_path: str | None = None

    def fail(self, message: str) -> None:
        self.status = "FAIL"
        self.errors.append(message)

    def to_json(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "kind": self.kind,
            "status": self.status,
            "result_path": self.result_path,
            "stdout_path": self.stdout_path,
            "stderr_path": self.stderr_path,
            "duration_sec": round(self.duration_sec, 6),
            "exit_code": self.exit_code,
            "last_exit_code": self.last_exit_code,
            "command": self.command,
            "commands": self.commands,
            "environment": self.environment,
            "compare_exit_code": self.compare_exit_code,
            "checks": self.checks,
            "errors": self.errors,
            "metadata_path": self.metadata_path,
        }


def timestamp() -> str:
    return _dt.datetime.now().strftime("%Y%m%d-%H%M%S")


def rel(path: Path) -> str:
    try:
        return str(path.relative_to(ROOT))
    except ValueError:
        return str(path)


def command_text(command: Sequence[str]) -> str:
    return subprocess.list2cmdline(list(command)) if os.name == "nt" else shlex.join(command)


def write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def run_logged(
    scenario: ScenarioResult,
    command: Sequence[str],
    out_dir: Path,
    env_overrides: dict[str, str] | None = None,
    stdin_text: str | None = None,
    label: str = "command",
    timeout: float | None = None,
) -> subprocess.CompletedProcess[str]:
    """Run one command and persist stdout/stderr/command/duration."""
    out_dir.mkdir(parents=True, exist_ok=True)
    stdout_path = out_dir / f"{label}.stdout.log"
    stderr_path = out_dir / f"{label}.stderr.log"
    env = os.environ.copy()
    # The gate owns no inherited heuristic switches in a clean matrix run.
    for name in GATE_ENV_NAMES:
        env.pop(name, None)
    if env_overrides:
        env.update(env_overrides)
    if not scenario.command:
        scenario.command = list(command)
    scenario.environment = dict(env_overrides or {})
    started = time.monotonic()
    command_exit_code: int | None = None
    with stdout_path.open("w", encoding="utf-8", errors="replace") as stdout, \
         stderr_path.open("w", encoding="utf-8", errors="replace") as stderr:
        try:
            completed = subprocess.run(
                list(command),
                cwd=ROOT,
                env=env,
                input=stdin_text,
                text=True,
                stdout=stdout,
                stderr=stderr,
                timeout=timeout,
                check=False,
            )
            command_exit_code = completed.returncode
        except subprocess.TimeoutExpired as error:
            command_exit_code = -999
            scenario.fail(f"{label} timed out after {timeout} seconds: {error}")
        except OSError as error:
            command_exit_code = -998
            scenario.fail(f"{label} could not be started: {error}")
    scenario.duration_sec += time.monotonic() - started
    if scenario.exit_code is None:
        scenario.exit_code = command_exit_code
    scenario.last_exit_code = command_exit_code
    scenario.commands.append({
        "label": label,
        "command": list(command),
        "exit_code": command_exit_code,
    })
    scenario.stdout_path = rel(stdout_path)
    scenario.stderr_path = rel(stderr_path)
    return subprocess.CompletedProcess(
        list(command), command_exit_code if command_exit_code is not None else -998, "", "")


def expect_zero(scenario: ScenarioResult, label: str) -> None:
    if scenario.last_exit_code != 0:
        scenario.fail(f"{label} exited with {scenario.last_exit_code}")
    else:
        scenario.checks.append(f"{label}: exit 0")


def write_metadata(scenario: ScenarioResult, out_dir: Path) -> None:
    path = out_dir / "scenario.json"
    scenario.metadata_path = rel(path)
    write_text(path, json.dumps(scenario.to_json(), indent=2, ensure_ascii=False) + "\n")


def unit_scenario(args: argparse.Namespace, out_root: Path) -> list[ScenarioResult]:
    results: list[ScenarioResult] = []
    (ROOT / ".build-tmp").mkdir(parents=True, exist_ok=True)
    (ROOT / "bin").mkdir(parents=True, exist_ok=True)

    if args.build:
        scenario = ScenarioResult("build-main", "unit")
        out_dir = out_root / "unit" / "build-main"
        run_logged(
            scenario,
            ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", "./build.ps1", "-Fast"],
            out_dir,
            label="build",
            timeout=1800,
        )
        expect_zero(scenario, "main build")
        write_metadata(scenario, out_dir)
        results.append(scenario)

        scenario = ScenarioResult("build-compact-gpu", "unit")
        out_dir = out_root / "unit" / "build-compact-gpu"
        run_logged(
            scenario,
            [
                str(MSYS_GXX), *COMPILE_FLAGS, "-o", rel(COMPACT_EXE),
                "tests/face-cavity-gpu.cpp", "-ld3d11", "-ld3dcompiler", "-ldxgi",
            ],
            out_dir,
            label="build",
            timeout=1800,
        )
        expect_zero(scenario, "compact GPU build")
        write_metadata(scenario, out_dir)
        results.append(scenario)

        test_builds = [
            ("gate-options", "tests/face-nofit-gate-options.cpp", BUILD_TMP / "face-nofit-gate-options-regression.exe"),
            ("backend", "tests/face-nofit-backend.cpp", BUILD_TMP / "nofit-backend-regression.exe"),
            ("localization-cache", "tests/face-localization-cache.cpp", BUILD_TMP / "face-localization-cache-regression.exe"),
            ("production-localization", "tests/face-cavity-production-localization.cpp", BUILD_TMP / "face-cavity-production-localization-regression.exe"),
            ("source-prescreen", "tests/face-cavity-source-prescreen.cpp", BUILD_TMP / "face-cavity-source-prescreen-regression.exe"),
            ("nofit-filter", "tests/nofit-filter-regression.cpp", BUILD_TMP / "nofit-filter-regression.exe"),
        ]
        for name, source, executable in test_builds:
            scenario = ScenarioResult(f"build-{name}", "unit")
            out_dir = out_root / "unit" / f"build-{name}"
            run_logged(
                scenario,
                [str(MSYS_GXX), *COMPILE_FLAGS, "-o", rel(executable), source],
                out_dir,
                label="build",
                timeout=1800,
            )
            expect_zero(scenario, f"{name} build")
            write_metadata(scenario, out_dir)
            results.append(scenario)

    test_runs = [
        ("gate-options-regression", BUILD_TMP / "face-nofit-gate-options-regression.exe"),
        ("backend-regression", BUILD_TMP / "nofit-backend-regression.exe"),
        ("localization-cache-regression", BUILD_TMP / "face-localization-cache-regression.exe"),
        ("production-localization-regression", BUILD_TMP / "face-cavity-production-localization-regression.exe"),
        ("source-prescreen-regression", BUILD_TMP / "face-cavity-source-prescreen-regression.exe"),
        ("nofit-filter-regression", BUILD_TMP / "nofit-filter-regression.exe"),
        ("selftest", BIN / "cavity-packer.exe"),
    ]
    for name, executable in test_runs:
        scenario = ScenarioResult(name, "unit")
        out_dir = out_root / "unit" / name
        command = [rel(executable)]
        if name == "selftest":
            command.append("--selftest")
        run_logged(scenario, command, out_dir, label="run", timeout=1800)
        expect_zero(scenario, name)
        write_metadata(scenario, out_dir)
        results.append(scenario)
    return results


def _gate_command(delay_ms: int, case_limit: int) -> str:
    return " ".join([
        ".build-tmp\\face-nofit-layout-compact.exe",
        "--nofit-layout-gate",
        "tests\\face-nofit-roots-compact-gpu.hlsl",
        PROBLEM.replace("/", "\\"),
        CHECKPOINT.replace("/", "\\"),
        str(delay_ms),
        "debug",
        str(case_limit),
    ])


def _cmd_with_environment(assignments: dict[str, str], executable_command: str) -> list[str]:
    """Build a cmd.exe invocation with a private process environment.

    cmd.exe expands ``%VAR%`` on a command line before executing an inline
    ``set``; the child executable nevertheless receives the values set earlier
    in the same /c command.  Clearing every known gate variable prevents a
    caller's shell environment from leaking into an unrelated scenario.
    """
    parts: list[str] = []
    # Do not quote ``set NAME=value`` here.  Through WSL's Windows interop the
    # quoted spelling creates the variable in cmd.exe but does not expose it to
    # the subsequently launched Win32 child; the unquoted spelling does.  The
    # gate values are all simple decimal/flag tokens, so no whitespace or shell
    # metacharacter quoting is required.
    for name in GATE_ENV_NAMES:
        parts.append(f"set {name}=")
    for name, value in assignments.items():
        parts.append(f"set {name}={value}")
    parts.append(executable_command)
    return ["cmd.exe", "/c", "&& ".join(parts)]


def load_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def compare_results(scenario: ScenarioResult, baseline: Path, candidate: Path, out_dir: Path) -> None:
    if not baseline.exists():
        scenario.fail(f"baseline missing: {rel(baseline)}")
        return
    command = [
        sys.executable,
        "tools/compare_nofit_gate_results.py",
        "--baseline", str(baseline),
        "--candidate", str(candidate),
    ]
    completed = run_logged(scenario, command, out_dir, label="compare", timeout=300)
    scenario.compare_exit_code = completed.returncode
    if completed.returncode == 0:
        scenario.checks.append("stable-field compare: PASS")
    else:
        scenario.fail(f"stable-field compare failed with exit {completed.returncode}")


def gpu_cases(document: Any) -> list[dict[str, Any]]:
    cases = document.get("cases") if isinstance(document, dict) else None
    if not isinstance(cases, list):
        return []
    result = []
    for case in cases:
        gpu = case.get("gpu") if isinstance(case, dict) else None
        if isinstance(gpu, dict):
            result.append(gpu)
    return result


def require(condition: bool, scenario: ScenarioResult, message: str) -> None:
    if condition:
        scenario.checks.append(message)
    else:
        scenario.fail(message)


def check_cache_accounting(scenario: ScenarioResult, gpu: dict[str, Any], label: str) -> None:
    def val(key: str) -> int:
        return int(gpu.get(key, -1))

    require(val("localization_cache_entries") ==
            val("localization_geometry_cache_entries") + val("localization_line_cache_entries"),
            scenario, f"{label}: cache entries = geometry + line entries")
    require(val("localization_cache_bytes") ==
            val("localization_geometry_cache_bytes") + val("localization_line_cache_bytes"),
            scenario, f"{label}: cache bytes = geometry + line bytes")
    require(val("localization_cache_inserts") ==
            val("localization_geometry_cache_inserts") + val("localization_line_cache_inserts"),
            scenario, f"{label}: cache inserts = geometry + line inserts")
    require(val("localization_cache_evictions") ==
            val("localization_geometry_cache_evictions") + val("localization_line_cache_evictions"),
            scenario, f"{label}: cache evictions = geometry + line evictions")
    # A cold localization stores both levels in one best-effort block.  Equal
    # insert counts and entries-minus-evictions accounting mean there is no
    # geometry-only / partial cache record and no unresolved placeholder.
    require(val("localization_geometry_cache_inserts") ==
            val("localization_line_cache_inserts"),
            scenario, f"{label}: geometry and line cache inserted together")
    calls = val("localization_cache_hits") + val("localization_cache_misses") + \
            val("localization_cache_bypasses")
    require(calls == val("arrangements_entered"),
            scenario, f"{label}: cache calls (hit+miss+bypass) equal arrangements")


def check_full_debug(scenario: ScenarioResult, document: Any) -> None:
    gpus = gpu_cases(document)
    require(len(gpus) == 1, scenario, "full debug has one GPU case")
    if len(gpus) != 1:
        return
    gpu = gpus[0]
    expected = {
        "outcome": "excluded",
        "arrangements_entered": 3,
        "triples_generated": 7_373_340,
        "gpu_root_records_returned": 225_625,
        "angles_checked_against_polygon": 124_830,
        "support_lines_after_filter": 19_824,
        "cavity_localized_support_lines": 1_080,
        "local_verification_solids": 102,
        "cavity_eroded_cells": 91,
        "moving_inscribed_radius": 34.799992861025,
        "localization_cache_hits": 0,
        "localization_cache_misses": 3,
        "localization_cache_bypasses": 0,
        "localization_cache_entries": 6,
        "localization_cache_bytes": 3_401_216,
    }
    for key, wanted in expected.items():
        actual = gpu.get(key)
        require(actual == wanted, scenario, f"full debug {key}={actual!r} (expected {wanted!r})")
    check_cache_accounting(scenario, gpu, "full debug")


def check_4samples(scenario: ScenarioResult, document: Any) -> None:
    gpus = gpu_cases(document)
    require(len(gpus) == 4, scenario, "4 samples has four GPU cases")
    require(all(gpu.get("outcome") == "excluded" for gpu in gpus),
            scenario, "4 samples all excluded")
    for index, gpu in enumerate(gpus, start=1):
        check_cache_accounting(scenario, gpu, f"4 samples case {index}")


def check_cache_off(scenario: ScenarioResult, document: Any) -> None:
    options = document.get("effective_options", {}) if isinstance(document, dict) else {}
    require(options.get("localization_cache_enabled") is False,
            scenario, "cache-off effective_options.localization_cache_enabled=false")
    gpus = gpu_cases(document)
    require(len(gpus) == 4, scenario, "cache-off has four GPU cases")
    for index, gpu in enumerate(gpus, start=1):
        label = f"cache-off case {index}"
        require(gpu.get("outcome") == "excluded", scenario, f"{label}: excluded")
        checks = {
            "localization_cache_bypasses": 3,
            "localization_cache_hits": 0,
            "localization_cache_misses": 0,
            "localization_cache_entries": 0,
            "localization_cache_bytes": 0,
        }
        for key, wanted in checks.items():
            require(gpu.get(key) == wanted,
                    scenario, f"{label}: {key}={gpu.get(key)!r} (expected {wanted!r})")
        check_cache_accounting(scenario, gpu, label)


def check_warm(scenario: ScenarioResult, document: Any) -> None:
    options = document.get("effective_options", {}) if isinstance(document, dict) else {}
    require(options.get("localization_cache_warm_probe") is True,
            scenario, "warm effective_options.localization_cache_warm_probe=true")
    cases = document.get("cases", []) if isinstance(document, dict) else []
    require(len(cases) == 1, scenario, "warm probe has one case")
    if len(cases) != 1 or not isinstance(cases[0].get("warm_repeat"), dict):
        scenario.fail("warm probe has no warm_repeat object")
        return
    cold = cases[0].get("gpu", {})
    warm = cases[0]["warm_repeat"]
    require(warm.get("outcome") == "excluded", scenario, "warm_repeat outcome=excluded")
    warm_checks = {
        "localization_cache_hits": 3,
        "localization_cache_misses": 0,
        "localization_cache_geometry_hits": 3,
        "localization_cache_full_line_hits": 3,
    }
    for key, wanted in warm_checks.items():
        require(warm.get(key) == wanted,
                scenario, f"warm_repeat {key}={warm.get(key)!r} (expected {wanted!r})")
    require(warm.get("localization_cache_entries") == cold.get("localization_cache_entries") and
            warm.get("localization_cache_bytes") == cold.get("localization_cache_bytes"),
            scenario, "warm_repeat cache entries/bytes unchanged")
    for key in ("outcome", "arrangements_entered", "triples_generated",
                "gpu_root_records_returned", "angles_checked_against_polygon",
                "support_lines_after_filter", "cavity_localized_support_lines",
                "local_verification_solids", "cavity_eroded_cells",
                "moving_inscribed_radius"):
        require(warm.get(key) == cold.get(key),
                scenario, f"warm_repeat stable field {key} matches cold")
    check_cache_accounting(scenario, cold, "warm cold")
    check_cache_accounting(scenario, warm, "warm repeat")


def check_config_smoke(scenario: ScenarioResult, document: Any) -> None:
    options = document.get("effective_options", {}) if isinstance(document, dict) else {}
    require(options.get("verify_worker_pool") is False,
            scenario, "config smoke effective_options.verify_worker_pool=false")
    require(options.get("readback_group") == 7,
            scenario, "config smoke effective_options.readback_group=7")
    gpus = gpu_cases(document)
    require(len(gpus) == 1, scenario, "config smoke has one GPU case")
    if gpus:
        gpu = gpus[0]
        require(gpu.get("outcome") == "excluded", scenario, "config smoke outcome=excluded")
        require(gpu.get("compact_readback_group_size") == 7,
                scenario, "config smoke compact_readback_group_size=7")
        require(gpu.get("verify_worker_pool") is False,
                scenario, "config smoke gpu.verify_worker_pool=false")
        check_cache_accounting(scenario, gpu, "config smoke")


def check_budget(scenario: ScenarioResult, document: Any) -> None:
    options = document.get("effective_options", {}) if isinstance(document, dict) else {}
    require(options.get("debug") is True, scenario, "budget effective_options.debug=true")
    require(options.get("verify_worker_pool") is True,
            scenario, "budget effective_options.verify_worker_pool=true")
    require(options.get("readback_group") == 14,
            scenario, "budget effective_options.readback_group=14")
    require(options.get("localization_cache_enabled") is True,
            scenario, "budget effective_options.localization_cache_enabled=true")
    require(document.get("unlimited_budget") is False,
            scenario, "budget smoke unlimited_budget=false")
    gpus = gpu_cases(document)
    require(len(gpus) == 1, scenario, "budget smoke has one GPU case")
    for index, gpu in enumerate(gpus, start=1):
        label = f"budget case {index}"
        require(gpu.get("outcome") == "unresolved",
                scenario, f"{label}: outcome=unresolved (no false excluded)")
        require(gpu.get("localization_cache_enabled") is True,
                scenario, f"{label}: cache remains enabled")
        check_cache_accounting(scenario, gpu, label)
        # Successful localization is the only thing that can enter either
        # cache.  The counters must remain internally consistent even when the
        # wall-clock cut happens at a different pipeline position.
        require(int(gpu.get("localization_cache_entries", -1)) >= 0 and
                int(gpu.get("localization_cache_inserts", -1)) >= 0,
                scenario, f"{label}: cache counters are complete nonnegative values")


def gate_scenarios(args: argparse.Namespace, out_root: Path) -> list[ScenarioResult]:
    baseline_paths = {
        "full": Path(args.baseline_full),
        "4samples": Path(args.baseline_4samples),
        "cache_off": Path(args.baseline_cache_off),
        "warm": Path(args.baseline_warm),
        "config_smoke": Path(args.baseline_config_smoke),
        "budget": Path(args.baseline_budget),
    }
    specs = [
        ("full-debug-1", "full", 0, 1, {}, check_full_debug),
        ("4samples", "4samples", 0, 4, {}, check_4samples),
        ("cache-off-4samples", "cache_off", 0, 4,
         {"NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE": "1"}, check_cache_off),
        ("warm-probe-1", "warm", 0, 1,
         {"NOFIT_CAVITY_CACHE_WARM_PROBE": "1"}, check_warm),
        ("config-smoke-1", "config_smoke", 0, 1,
         {"NOFIT_DISABLE_VERIFY_POOL": "1", "NOFIT_READBACK_GROUP": "7"}, check_config_smoke),
    ]
    if not args.skip_budget:
        specs.append(("budget-smoke-500", "budget", 500, 1, {}, check_budget))

    results: list[ScenarioResult] = []
    for name, baseline_key, delay_ms, case_limit, assignments, checker in specs:
        scenario = ScenarioResult(name, "gate")
        out_dir = out_root / "gate" / name
        out_dir.mkdir(parents=True, exist_ok=True)
        command = _cmd_with_environment(assignments, _gate_command(delay_ms, case_limit))
        run_logged(scenario, command, out_dir, env_overrides=assignments, label="gate", timeout=1800)
        expect_zero(scenario, f"{name} process")
        stdout_raw = out_dir / "gate.stdout.log"
        stderr_raw = out_dir / "gate.stderr.log"
        result_path = out_dir / "result.json"
        if stdout_raw.exists():
            try:
                document = load_json(stdout_raw)
                write_text(result_path, json.dumps(document, indent=2, ensure_ascii=False) + "\n")
                scenario.result_path = rel(result_path)
            except (OSError, json.JSONDecodeError) as error:
                scenario.fail(f"{name}: stdout is not valid JSON: {error}")
                document = None
        else:
            document = None
            scenario.fail(f"{name}: no stdout captured")
        debug_path = out_dir / "debug.log"
        if stderr_raw.exists():
            write_text(debug_path, stderr_raw.read_text(encoding="utf-8", errors="replace"))
        if document is not None:
            checker(scenario, document)
            compare_results(scenario, baseline_paths[baseline_key], result_path, out_dir)
        write_metadata(scenario, out_dir)
        results.append(scenario)
        if scenario.status != "PASS" and not args.continue_on_error:
            break
    return results


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("unit", "gate", "all"), default="all")
    build_group = parser.add_mutually_exclusive_group()
    build_group.add_argument("--build", action="store_true", default=True,
                             help="build the main program, compact GPU gate and unit binaries")
    build_group.add_argument("--no-build", action="store_false", dest="build",
                             help="reuse existing binaries and run tests/gates")
    parser.add_argument("--baseline-full", default=DEFAULT_BASELINES["full"])
    parser.add_argument("--baseline-4samples", default=DEFAULT_BASELINES["4samples"])
    parser.add_argument("--baseline-cache-off", default=DEFAULT_BASELINES["cache_off"])
    parser.add_argument("--baseline-warm", default=DEFAULT_BASELINES["warm"])
    parser.add_argument("--baseline-config-smoke", default=DEFAULT_BASELINES["config_smoke"])
    parser.add_argument("--baseline-budget", default=DEFAULT_BASELINES["budget"])
    parser.add_argument("--out-root", default=None)
    parser.add_argument("--skip-budget", action="store_true")
    parser.add_argument("--continue-on-error", action="store_true")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    out_root = Path(args.out_root) if args.out_root else ROOT / "runs" / f"nofit-test-matrix-{timestamp()}"
    if not out_root.is_absolute():
        out_root = ROOT / out_root
    out_root.mkdir(parents=True, exist_ok=True)

    results: list[ScenarioResult] = []
    if args.mode in ("unit", "all"):
        results.extend(unit_scenario(args, out_root))
        if any(r.status != "PASS" for r in results) and not args.continue_on_error:
            return _finish(args, out_root, results)
    if args.mode in ("gate", "all"):
        results.extend(gate_scenarios(args, out_root))

    return _finish(args, out_root, results)


def _finish(args: argparse.Namespace, out_root: Path, results: list[ScenarioResult]) -> int:
    summary = {
        "out_root": rel(out_root),
        "timestamp": timestamp(),
        "mode": args.mode,
        "build": args.build,
        "skip_budget": args.skip_budget,
        "passed": sum(r.status == "PASS" for r in results),
        "failed": sum(r.status == "FAIL" for r in results),
        "scenarios": [r.to_json() for r in results],
    }
    write_text(out_root / "matrix-summary.json", json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    # Preserve the old shell-friendly rule: any non-budget scenario failure
    # makes the matrix nonzero.  Budget failures are also failures here when a
    # budget scenario was explicitly requested; --skip-budget removes it.
    return 0 if summary["failed"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
