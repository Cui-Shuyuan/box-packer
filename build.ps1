param([string]$Compiler = 'g++', [switch]$Fast)

$ErrorActionPreference = 'Stop'
$bin = Join-Path $PSScriptRoot 'bin'
$scratch = Join-Path $PSScriptRoot '.build-tmp'
New-Item -ItemType Directory -Force -Path $bin, $scratch | Out-Null
$flags = @('-std=c++20', '-O3', '-DNDEBUG', '-pthread', '-static', "-I$PSScriptRoot/src")
if ($Fast) {
    # Build for the machine running the compiler. Do not distribute this binary
    # to a machine with a different CPU feature set.
    $flags += @('-march=native', '-flto')
}

$commonSources = @(
    'src/core/json.cpp',
    'src/core/geometry_io.cpp',
    'src/core/contour_geometry.cpp',
    'src/core/geometry_ops.cpp',
    'src/input/contact_model.cpp',
    'src/input/model.cpp',
    'src/solver/state.cpp',
    'src/solver/search_types.cpp',
    'src/solver/runtime_config.cpp',
    'src/solver/serialization.cpp',
    'src/solver/contact_fast.cpp',
    'src/solver/candidates.cpp',
    'src/solver/beam_search.cpp',
    'src/solver/result_output.cpp',
    'src/solver/standard_search.cpp',
    'src/input/cli.cpp'
)
$targets = [ordered]@{
    'cavity-packer.exe' = @('src/main.cpp', 'src/app/cli_runner.cpp', 'src/face_tiling.cpp', 'src/face_tiling_model.cpp', 'src/face_tiling_contact.cpp', 'src/face_tiling_placement.cpp', 'src/face_tiling_probe.cpp', 'src/face_tiling_hardest_first.cpp', 'src/face_tiling_hardest_branching.cpp', 'src/face_tiling_hardest_context.cpp', 'src/face/layout_graph_search.cpp', 'src/face/layout_graph_search_internal_lns.cpp', 'src/face/layout_graph_search_helpers_1.cpp', 'src/face/layout_graph_search_helpers_2.cpp', 'src/face/layout_graph_search_helpers_3.cpp', 'src/face/layout_graph_search_helpers_4.cpp', 'src/face/layout_graph_search_entry.cpp') + $commonSources
}

$originalTempPaths = @{}
foreach ($name in 'TEMP', 'TMP', 'TMPDIR') {
    $originalTempPaths[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
    [Environment]::SetEnvironmentVariable($name, $scratch, 'Process')
}
try {
    foreach ($target in $targets.Keys) {
        $sources = $targets[$target] | ForEach-Object { Join-Path $PSScriptRoot $_ }
        $executable = Join-Path $bin $target
        & $Compiler @flags -o $executable @sources
        if ($LASTEXITCODE -ne 0) {
            throw "Could not compile $target (exit $LASTEXITCODE)"
        }
    }
} finally {
    foreach ($name in $originalTempPaths.Keys) {
        [Environment]::SetEnvironmentVariable($name, $originalTempPaths[$name], 'Process')
    }
}
