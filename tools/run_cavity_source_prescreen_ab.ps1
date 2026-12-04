param(
    [int]$TimeSec = 300,
    [int]$Threads = 8,
    [double]$CavityProofMs = 150,
    [int]$CavityProofAudit = 0
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$runRoot = Join-Path $root "runs/seti-cavity-source-prescreen-v2-ab-$stamp"
$controlDir = Join-Path $runRoot 'control'
$treatmentDir = Join-Path $runRoot 'treatment'
New-Item -ItemType Directory -Force -Path $controlDir, $treatmentDir | Out-Null
$exe = Join-Path $root 'bin/cavity-packer.exe'
$input = Join-Path $root 'runs/seti-scad-direct-20261128-221805/full/input.json'

# Prefer the control checkpoint from the immediately preceding source-prescreen
# A/B. Fall back in the documented order only when that exact file is absent.
$preferredResume = Join-Path $root 'runs/seti-cavity-source-prescreen-ab-20261130-035651/control/checkpoint.bin'
$postPrescreenFallback = Join-Path $root 'runs/seti-cavity-postprescreen-ab-20261130-035651/control/checkpoint.bin'
$localizationFallback = Join-Path $root 'runs/seti-cavity-localization-ab-20261130-025020/control/checkpoint.bin'
$postRefactorFallback = Join-Path $root 'runs/seti-postrefactor-debug-30min-20261130-012039/checkpoint.bin'
$resume = if (Test-Path $preferredResume) { $preferredResume }
          elseif (Test-Path $postPrescreenFallback) { $postPrescreenFallback }
          elseif (Test-Path $localizationFallback) { $localizationFallback }
          else { $postRefactorFallback }

$common = @(
    '--face-tiling',
    '--input', $input,
    '--resume', $resume,
    '--time', "$TimeSec",
    '--threads', "$Threads",
    '--cavity-constraints',
    '--local-rect-cover',
    '--largest-remaining-cavity-exact-prune',
    '--cavity-proof-ms', "$CavityProofMs",
    '--debug-profile',
    '--cavity-metrics',
    '--checkpoint-every-sec', '300'
)
if ($CavityProofAudit -gt 0) {
    $common += @('--cavity-proof-audit', "$CavityProofAudit")
}
# Both runs intentionally omit --cavity-line-localization.
$controlArgs = $common + @('--output', $controlDir)
$treatmentArgs = $common + @('--cavity-source-prescreen', '--output', $treatmentDir)

function Quote-Argument([string]$value) {
    if ($value -match '\s') { return '"' + $value.Replace('"','\"') + '"' }
    return $value
}
function Start-AbChild([string]$outputDir, [string[]]$childArgs) {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $exe
    $psi.WorkingDirectory = $root
    $psi.UseShellExecute = $false
    $psi.CreateNoWindow = $true
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.Arguments = (($childArgs | ForEach-Object { Quote-Argument $_ }) -join ' ')
    $process = New-Object System.Diagnostics.Process
    $process.StartInfo = $psi
    $started = Get-Date
    if (-not $process.Start()) { throw "Could not start $exe" }
    $stdoutTask = $process.StandardOutput.ReadToEndAsync()
    $stderrTask = $process.StandardError.ReadToEndAsync()
    return [ordered]@{
        process = $process
        started = $started
        stdout_task = $stdoutTask
        stderr_task = $stderrTask
        output_dir = $outputDir
    }
}

$control = Start-AbChild $controlDir $controlArgs
$treatment = Start-AbChild $treatmentDir $treatmentArgs
$manifest = [ordered]@{
    schema = 'cavity-source-prescreen-ab-launch/v1'
    binary = $exe
    input = $input
    preferred_checkpoint = $preferredResume
    post_prescreen_fallback_checkpoint = $postPrescreenFallback
    localization_fallback_checkpoint = $localizationFallback
    post_refactor_fallback_checkpoint = $postRefactorFallback
    checkpoint = $resume
    time_sec = $TimeSec
    threads = $Threads
    cavity_proof_ms = $CavityProofMs
    cavity_proof_audit = $CavityProofAudit
    feature_switch = '--cavity-source-prescreen'
    line_localization_enabled = $false
    started_utc = (Get-Date).ToUniversalTime().ToString('o')
    control = [ordered]@{
        pid = $control.process.Id
        start_local = $control.started.ToString('o')
        output_dir = $controlDir
        stdout = (Join-Path $controlDir 'stdout.log')
        stderr = (Join-Path $controlDir 'stderr.log')
        result = (Join-Path $controlDir 'result.json')
        arguments = $controlArgs
    }
    treatment = [ordered]@{
        pid = $treatment.process.Id
        start_local = $treatment.started.ToString('o')
        output_dir = $treatmentDir
        stdout = (Join-Path $treatmentDir 'stdout.log')
        stderr = (Join-Path $treatmentDir 'stderr.log')
        result = (Join-Path $treatmentDir 'result.json')
        arguments = $treatmentArgs
    }
}
$manifest | ConvertTo-Json -Depth 8 | Set-Content -Encoding UTF8 (Join-Path $runRoot 'launch.json')

$control.process.WaitForExit()
$treatment.process.WaitForExit()
$controlStdout = $control.stdout_task.GetAwaiter().GetResult()
$controlStderr = $control.stderr_task.GetAwaiter().GetResult()
$treatmentStdout = $treatment.stdout_task.GetAwaiter().GetResult()
$treatmentStderr = $treatment.stderr_task.GetAwaiter().GetResult()
Set-Content -Encoding UTF8 (Join-Path $controlDir 'stdout.log') $controlStdout
Set-Content -Encoding UTF8 (Join-Path $controlDir 'stderr.log') $controlStderr
Set-Content -Encoding UTF8 (Join-Path $treatmentDir 'stdout.log') $treatmentStdout
Set-Content -Encoding UTF8 (Join-Path $treatmentDir 'stderr.log') $treatmentStderr
$completion = [ordered]@{
    schema = 'cavity-source-prescreen-ab-completion/v1'
    finished_utc = (Get-Date).ToUniversalTime().ToString('o')
    control_exit_code = $control.process.ExitCode
    treatment_exit_code = $treatment.process.ExitCode
    control_result_exists = Test-Path (Join-Path $controlDir 'result.json')
    treatment_result_exists = Test-Path (Join-Path $treatmentDir 'result.json')
    control_stderr_empty = [string]::IsNullOrWhiteSpace($controlStderr)
    treatment_stderr_empty = [string]::IsNullOrWhiteSpace($treatmentStderr)
}
$completion | ConvertTo-Json -Depth 5 | Set-Content -Encoding UTF8 (Join-Path $runRoot 'completion.json')
Write-Output $runRoot
[System.Environment]::Exit(0)
