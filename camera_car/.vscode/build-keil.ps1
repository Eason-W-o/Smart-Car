$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$project = Join-Path $projectRoot 'demo\mdk\rt1064.uvprojx'
$candidates = @(
    (Join-Path $env:LOCALAPPDATA 'Keil_v5\UV4\UV4.exe'),
    'C:\Keil_v5\UV4\UV4.exe',
    'D:\Keil_v5\UV4\UV4.exe',
    'C:\Program Files\Keil_v5\UV4\UV4.exe',
    'C:\Program Files (x86)\Keil_v5\UV4\UV4.exe'
)
$uv4 = $candidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (-not $uv4) { throw "未找到 Keil UV4.exe。请安装 MDK 或修改 .vscode/build-keil.ps1 里的路径。" }
if (-not (Test-Path -LiteralPath $project)) { throw "找不到工程: $project" }
$logDir = Join-Path $projectRoot 'build_logs'
New-Item -ItemType Directory -Path $logDir -Force | Out-Null
$log = Join-Path $logDir ('build_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '.log')
Write-Host "Keil: $uv4"
Write-Host "Project: $project"
$argsForKeil = @('-b', ('"' + $project + '"'), '-j0', '-o', ('"' + $log + '"'))
$process = Start-Process -FilePath $uv4 -ArgumentList $argsForKeil -WorkingDirectory (Split-Path $project) -WindowStyle Hidden -Wait -PassThru
if (-not (Test-Path -LiteralPath $log)) { throw "Keil 没有生成编译日志: $log" }
$output = Get-Content -LiteralPath $log -Raw
Write-Host $output
if ($process.ExitCode -ne 0 -or $output -notmatch '- 0 Error\(s\)') {
    Write-Error "编译失败（exit code $($process.ExitCode)），详见 $log"
    exit 1
}
$hex = Join-Path $projectRoot 'demo\mdk\Objects\rt1064.hex'
Write-Host "编译成功: $hex"
