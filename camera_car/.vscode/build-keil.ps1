$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$uv4 = Join-Path $env:LOCALAPPDATA 'Keil_v5\UV4\UV4.exe'
$project = Join-Path $projectRoot 'demo\mdk\rt1064.uvprojx'
$logDir = 'D:\Codex File\dialogue file\智能车编译日志'
if (-not (Test-Path -LiteralPath $uv4)) { throw "Cannot find Keil: $uv4" }
if (-not (Test-Path -LiteralPath $project)) { throw "Cannot find project: $project" }
New-Item -ItemType Directory -Path $logDir -Force | Out-Null
$log = Join-Path $logDir ('build_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '.log')
$argsForKeil = @('-b', ('"' + $project + '"'), '-j0', '-o', ('"' + $log + '"'))
Write-Host "Building Keil project: $project"
$process = Start-Process -FilePath $uv4 -ArgumentList $argsForKeil -WorkingDirectory (Split-Path $project) -WindowStyle Hidden -Wait -PassThru
if (Test-Path -LiteralPath $log) {
    $output = Get-Content -LiteralPath $log -Raw
    Write-Host $output
} else { throw "Keil did not create a build log: $log" }
Write-Host "Build log: $log"
if ($process.ExitCode -ne 0 -or $output -notmatch '- 0 Error\(s\)') {
    Write-Error "Keil build did not complete successfully (exit code $($process.ExitCode))."
    exit 1
}
Write-Host "Firmware: $(Join-Path $projectRoot 'demo\mdk\Objects\rt1064.hex')"
