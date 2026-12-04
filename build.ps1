param([string]$Compiler = 'g++', [switch]$Fast)

$ErrorActionPreference = 'Stop'
$bin = Join-Path $PSScriptRoot 'bin'
$scratch = Join-Path $PSScriptRoot '.build-tmp'
New-Item -ItemType Directory -Force -Path $bin, $scratch | Out-Null
$flags = @('-std=c++20', '-O3', '-DNDEBUG', '-pthread', '-static')
if ($Fast) {
    # Build for the machine running the compiler. Do not distribute this binary
    # to a machine with a different CPU feature set.
    $flags += @('-march=native', '-flto')
}

$targets = [ordered]@{
    'cavity-packer.exe' = 'src/main.cpp'
    'local-repack.exe'  = 'src/local_repack.cpp'
}

$originalTempPaths = @{}
foreach ($name in 'TEMP', 'TMP', 'TMPDIR') {
    $originalTempPaths[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
    [Environment]::SetEnvironmentVariable($name, $scratch, 'Process')
}
try {
    foreach ($target in $targets.Keys) {
        $source = Join-Path $PSScriptRoot $targets[$target]
        $executable = Join-Path $bin $target
        & $Compiler @flags -o $executable $source
        if ($LASTEXITCODE -ne 0) {
            throw "Could not compile $target (exit $LASTEXITCODE)"
        }
    }
} finally {
    foreach ($name in $originalTempPaths.Keys) {
        [Environment]::SetEnvironmentVariable($name, $originalTempPaths[$name], 'Process')
    }
}
