param(
    [string]$InputJson = "D:\3dprint\packing-tools\box-packer\runs\seti-scad-direct-20261128-221805\full\input.json",
    [string]$Output = "",
    [string]$Resume = "",
    [Parameter(Mandatory = $true)] [double]$Seconds,
    [int]$Threads = 8,
    [double]$ProgressSeconds = 10.0,
    [int]$MaxTrials = 0,
    [int]$CheckpointEverySec = 30
)

$ErrorActionPreference = "Stop"
$exe = "D:\3dprint\packing-tools\box-packer\bin\cavity-packer.exe"
if ([string]::IsNullOrWhiteSpace($Output)) {
    $Output = "D:\3dprint\packing-tools\box-packer\runs\console-" + (Get-Date -Format "yyyyMMdd-HHmmss")
}
New-Item -ItemType Directory -Force -Path $Output | Out-Null

$args = @(
    "--input", $InputJson,
    "--output", $Output,
    "--face-tiling",
    "--hardest-first",
    "--time", $Seconds,
    "--hardest-first-batch", 8,
    "--hardest-first-max-trials-per-frame", $MaxTrials,
    "--hardest-first-progress-every-sec", $ProgressSeconds,
    "--checkpoint-every-sec", $CheckpointEverySec,
    "--threads", $Threads
)
if (-not [string]::IsNullOrWhiteSpace($Resume)) {
    $args += @("--resume", $Resume)
}

Write-Host "============================================================"
Write-Host " cavity-packer foreground service"
Write-Host " output : $Output"
Write-Host " resume : $(if ($Resume) { $Resume } else { '<empty-box>' })"
Write-Host " threads: $Threads   progress: ${ProgressSeconds}s"
Write-Host "============================================================"
Write-Host ""
$logPath = Join-Path $Output "console.log"
& $exe @args 2>&1 | Tee-Object -FilePath $logPath
$exitCode = $LASTEXITCODE
Write-Host "console log: $logPath"
Write-Host ""
Write-Host "cavity-packer exited with code $exitCode"
Write-Host "Press Enter to close this console..."
[void][Console]::ReadLine()
