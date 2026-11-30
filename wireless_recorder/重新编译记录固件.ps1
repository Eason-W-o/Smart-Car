$ErrorActionPreference = 'Stop'
$recorderDir = $PSScriptRoot
$projectDir = Split-Path -Parent (Split-Path -Parent $recorderDir)
$buildId = (& python (Join-Path $recorderDir 'build_profile.py')).Trim()
if ($LASTEXITCODE -ne 0) { throw '生成固件参数快照失败' }
$projectFile = Join-Path $projectDir 'demo\mdk\rt1064.uvprojx'
$buildLog = Join-Path $projectDir 'demo\mdk\run_recorder_build.log'
$buildProcess = Start-Process -FilePath 'C:\Keil_v5\UV4\UV4.exe' -ArgumentList @('-b', ('"' + $projectFile + '"'), '-o', ('"' + $buildLog + '"')) -WindowStyle Hidden -Wait -PassThru
if ($buildProcess.ExitCode -ne 0) { Get-Content -LiteralPath $buildLog -Tail 30; throw '编译失败，请先修复错误' }
$hexSource = Join-Path $projectDir 'demo\mdk\Objects\rt1064.hex'
$hexTarget = Join-Path $recorderDir 'run_recorder_460800.hex'
Copy-Item -LiteralPath $hexSource -Destination $hexTarget -Force
Copy-Item -LiteralPath $hexSource -Destination (Join-Path $projectDir 'demo\mdk\rt1064_run_recorder.hex') -Force
$profileDir = Join-Path (Join-Path $recorderDir 'firmware_profiles') $buildId
@{ build_id = $buildId; hex_sha256 = (Get-FileHash -LiteralPath $hexTarget -Algorithm SHA256).Hash; firmware = 'run_recorder_460800.hex' } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $profileDir 'firmware.json') -Encoding utf8
Get-Content -LiteralPath $buildLog -Tail 7
Write-Output ('生成固件：' + $hexTarget)
