<#
.SYNOPSIS
    在 VS Code 里驱动 Keil MDK 完成 RT1064 摄像头组工程的编译与烧录。

.DESCRIPTION
    一般由 .vscode/tasks.json 调用，也可以手动执行：

        powershell -NoProfile -ExecutionPolicy Bypass -File .vscode/build-keil.ps1 -Action build

    -Action 可选：
        build       增量编译（UV4 -b）
        rebuild     全量重新编译（UV4 -r）
        clean       清理中间文件（UV4 -c）
        flash       把当前固件烧录到小车（UV4 -f，使用 Keil 工程里已配好的调试器）
        build-flash 先全量编译，再烧录
        gui         用 Keil 打开本工程（改选项、看调试器设置时用）
        archive     把 Objects\rt1064.hex 另存为带时间戳的历史版本
        doctor      检查 Keil / 编译器 / 器件包 / 许可证状态

    约定：
        * 不带 -Action 时等价于 build，兼容旧版脚本的调用方式；
        * 编译诊断按「绝对路径(行号): error: 信息」输出，VS Code 可直接点击跳转；
        * 退出码 0 = 成功，1 = 失败。
#>
[CmdletBinding()]
param(
    [ValidateSet('build', 'rebuild', 'clean', 'flash', 'build-flash', 'gui', 'archive', 'doctor')]
    [string]$Action = 'build'
)

$ErrorActionPreference = 'Stop'

$ToolRoot    = $PSScriptRoot
$ProjectRoot = Split-Path -Parent $ToolRoot
$MdkDir      = Join-Path $ProjectRoot 'demo\mdk'
$ProjectFile = Join-Path $MdkDir 'rt1064.uvprojx'
$HexFile     = Join-Path $MdkDir 'Objects\rt1064.hex'
$LogDir      = Join-Path $ToolRoot 'logs'

function Write-Head([string]$Text) {
    Write-Host ''
    Write-Host "== $Text ==" -ForegroundColor Cyan
}

function Write-Diag([string]$Text) {
    Write-Host "[诊断] $Text" -ForegroundColor Yellow
}

function Stop-WithError([string]$Text) {
    Write-Host ''
    Write-Host "失败: $Text" -ForegroundColor Red
    exit 1
}

# ---------------------------------------------------------------------------
# 定位 Keil uVision
# ---------------------------------------------------------------------------
function Get-Uv4Path {
    $candidates = New-Object System.Collections.Generic.List[string]
    $candidates.Add('C:\Keil_v5\UV4\UV4.exe')
    if ($env:LOCALAPPDATA)  { $candidates.Add((Join-Path $env:LOCALAPPDATA 'Keil_v5\UV4\UV4.exe')) }
    if (${env:ProgramFiles}) { $candidates.Add((Join-Path ${env:ProgramFiles} 'Keil_v5\UV4\UV4.exe')) }
    if (${env:ProgramFiles(x86)}) { $candidates.Add((Join-Path ${env:ProgramFiles(x86)} 'Keil_v5\UV4\UV4.exe')) }
    foreach ($c in $candidates) {
        if ($c -and (Test-Path -LiteralPath $c)) { return $c }
    }
    return $null
}

# ---------------------------------------------------------------------------
# 把 Keil 日志整理成 VS Code 能跳转的格式
#   ..\..\demo\user\src\track.c(123): error: xxx
#   -> C:\...\camera_car\demo\user\src\track.c(123): error: xxx
# 同时兼容 AC5 的  "路径", line 12: error: #20: xxx  写法。
# ---------------------------------------------------------------------------
function Format-KeilLog {
    param([string]$Text)

    if ([string]::IsNullOrEmpty($Text)) { return }

    foreach ($line in ($Text -split "`r?`n")) {
        $l = $line

        # 1) AC5 写法  "路径", line 12: error: #20: xxx  ->  路径(12): error: xxx
        $l = [regex]::Replace(
            $l,
            '^\s*"(?<file>[^"]+)",\s*line\s*(?<line>\d+):\s*(?<sev>error|warning):\s*(?:#\d+:\s*)?(?<msg>.*)$',
            '${file}(${line}): ${sev}: ${msg}')

        # 2) 去掉诊断行前的缩进，保证 problemMatcher 从行首匹配
        if ($l -match '^\s+\S+\(\d+\):\s*(error|warning):') {
            $l = $l.TrimStart()
        }

        # 3) 相对路径 -> 绝对路径（Keil 的输出路径相对于 demo\mdk）
        if ($l -match '^(?:\.\.[\\/])+') {
            $l = [regex]::Replace($l, '^((?:\.\.[\\/])+)([^\s"\(\)]+)(.*)$', {
                param($m)
                $rel = $m.Groups[1].Value + $m.Groups[2].Value
                $abs = [System.IO.Path]::GetFullPath([System.IO.Path]::Combine($MdkDir, $rel))
                return $abs + $m.Groups[3].Value
            })
        }

        Write-Host $l
    }
}

# ---------------------------------------------------------------------------
# 调用 UV4 执行一次操作
# ---------------------------------------------------------------------------
function Invoke-Uv4 {
    param(
        [Parameter(Mandatory)][string]$Uv4Path,
        [Parameter(Mandatory)][string]$Flag,
        [Parameter(Mandatory)][string]$Title
    )

    if (-not (Test-Path -LiteralPath $LogDir)) {
        New-Item -ItemType Directory -Path $LogDir -Force | Out-Null
    }
    $stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
    $log = Join-Path $LogDir ("keil_{0}_{1}.log" -f $Action, $stamp)

    Write-Head $Title
    Write-Host ("    {0} {1} {2}" -f (Split-Path -Leaf $Uv4Path), $Flag, (Split-Path -Leaf $ProjectFile)) -ForegroundColor DarkGray

    $argList = @($Flag, ('"' + $ProjectFile + '"'), '-j0', '-o', ('"' + $log + '"'))
    $proc = Start-Process -FilePath $Uv4Path -ArgumentList $argList `
        -WorkingDirectory $MdkDir -WindowStyle Hidden -Wait -PassThru

    $text = ''
    if (Test-Path -LiteralPath $log) {
        $text = Get-Content -LiteralPath $log -Raw
        Format-KeilLog -Text $text
    }
    else {
        Write-Host '（Keil 没有生成日志文件：可能工程被占用或 UV4 立即退出）' -ForegroundColor Yellow
    }

    return [pscustomobject]@{
        ExitCode = $proc.ExitCode
        Log      = $log
        Text     = $text
    }
}

# ---------------------------------------------------------------------------
# 已知问题提示
# ---------------------------------------------------------------------------
function Show-KnownProblems {
    param([string]$Text)

    if ($Text -match 'is not supported by Toolchain') {
        Write-Diag 'Keil 认为目标设备不被当前工具链支持。'
        Write-Diag '本机排查结论：多半是 Arm 许可证失效（缓存许可证过期）导致 μVision 无法启用工具链。'
        Write-Diag '处理：打开 Keil → File → License Management，联网用 Arm 账号重新登录/激活，再重试。'
        Write-Diag '其次检查 Options for Target → Target 里的 ARM Compiler 是否为本机已安装版本。'
    }
    if ($Text -match 'cached license information has expired') {
        Write-Diag 'Arm 许可证缓存已过期，需要联网在 Keil 里重新激活（Ka005582 是官方说明）。'
    }
    if ($Text -match 'Cannot open project|Unable to open|cannot be opened') {
        Write-Diag 'Keil 打不开工程：确认没有另一个 Keil 实例占用 demo/mdk/rt1064.uvprojx。'
    }
    if ($Text -match 'No target found|Target .* not found') {
        Write-Diag '工程里找不到目标 nor_sdram_zf_dtcm：确认打开的是 demo/mdk/rt1064.uvprojx。'
    }
}

function Get-ProjectCompilerVersion {
    try {
        $xml = [xml](Get-Content -LiteralPath $ProjectFile -Raw)
        $cc = $xml.Project.Targets.Target.pCCUsed
        if ($cc -match '::V(?<v>\d+\.\d+)::') { return $Matches['v'] }
    }
    catch { }
    return $null
}

# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
if (-not (Test-Path -LiteralPath $ProjectFile)) {
    Stop-WithError "找不到 Keil 工程：$ProjectFile"
}

$uv4 = Get-Uv4Path
if (-not $uv4) {
    Stop-WithError '找不到 Keil uVision（UV4.exe）。请先安装 MDK，或把 UV4.exe 的路径加入本脚本 Get-Uv4Path 的候选列表。'
}

Write-Head '环境'
Write-Host ("    Keil      : {0}" -f $uv4)
Write-Host ("    工程      : {0}" -f $ProjectFile)
$projCompiler = Get-ProjectCompilerVersion
if ($projCompiler) { Write-Host ("    工程编译器: AC6 {0}" -f $projCompiler) }

switch ($Action) {

    'doctor' {
        Write-Head '环境自检'
        $issues = New-Object System.Collections.Generic.List[string]

        Write-Host ("[1] Keil UV4     : {0}" -f $uv4)
        $keilRoot = Split-Path (Split-Path $uv4)
        $packRoot = $null

        $toolsIni = Join-Path $keilRoot 'TOOLS.INI'
        if (Test-Path -LiteralPath $toolsIni) {
            $ini = Get-Content -LiteralPath $toolsIni -Raw
            if ($ini -match 'RTEPATH="([^"]+)"') { $packRoot = $Matches[1] }
        }
        if ($packRoot) {
            $exists = Test-Path -LiteralPath $packRoot
            Write-Host ("[2] 芯片包目录   : {0}  ({1})" -f $packRoot, $(if ($exists) { '存在' } else { '不存在' }))
            if (-not $exists) { $issues.Add("TOOLS.INI 里的 RTEPATH 不存在：$packRoot") }
        }

        # Arm Compiler 版本 + 许可证告警（armclang 把许可证错误写到 stderr）
        $acPath = Join-Path $keilRoot 'ARM\ARMCLANG\bin\armclang.exe'
        $acVersion = $null
        $acText = ''
        if (Test-Path -LiteralPath $acPath) {
            $psi = New-Object System.Diagnostics.ProcessStartInfo
            $psi.FileName = $acPath
            $psi.Arguments = '--version'
            $psi.RedirectStandardOutput = $true
            $psi.RedirectStandardError = $true
            $psi.UseShellExecute = $false
            $psi.CreateNoWindow = $true
            $p2 = [System.Diagnostics.Process]::Start($psi)
            $acText = $p2.StandardOutput.ReadToEnd() + $p2.StandardError.ReadToEnd()
            $p2.WaitForExit()
            if ($acText -match 'Component:\s*Arm Compiler for Embedded\s*([\d\.]+)') { $acVersion = $Matches[1] }
        }
        Write-Host ("[3] Arm Compiler : {0}" -f $(if ($acVersion) { "AC6 $acVersion" } else { '未找到' }))
        if (-not $acVersion) { $issues.Add('找不到 armclang.exe：Keil 安装不完整。') }
        if ($projCompiler -and $acVersion -and $projCompiler -ne $acVersion) {
            Write-Host ("    提示：工程记录 AC6 {0}，本机是 AC6 {1}；差异较大时要在 Keil 里改选编译器或装对应版本。" -f $projCompiler, $acVersion) -ForegroundColor Yellow
        }
        if ($acText -match 'license') {
            Write-Host '    许可证：armclang 报许可证问题，μVision 会拒绝编译。' -ForegroundColor Yellow
            $issues.Add('Arm 许可证失效/过期：打开 Keil → File → License Management，联网用 Arm 账号重新激活。')
        }

        if ($packRoot -and (Test-Path -LiteralPath $packRoot)) {
            $dfpDir = Join-Path $packRoot 'NXP\MIMXRT1064_DFP'
            if (Test-Path -LiteralPath $dfpDir) {
                $versions = Get-ChildItem -LiteralPath $dfpDir -Directory | Select-Object -ExpandProperty Name
                Write-Host ("[4] MIMXRT1064_DFP: {0}" -f ($versions -join ', '))
            }
            else {
                Write-Host '[4] MIMXRT1064_DFP: 未安装' -ForegroundColor Yellow
                $issues.Add('找不到 NXP.MIMXRT1064_DFP：在 Keil Pack Installer 里安装。')
            }
        }

        if (Test-Path -LiteralPath $HexFile) {
            $h = Get-Item -LiteralPath $HexFile
            Write-Host ("[5] 现有 HEX     : {0}  ({1:N0} 字节, {2})" -f $HexFile, $h.Length, $h.LastWriteTime)
        }
        else {
            Write-Host '[5] 现有 HEX     : 还没有，先编译一次'
        }

        Write-Host ''
        if ($issues.Count -eq 0) {
            Write-Host '自检完成：没有发现阻塞项。' -ForegroundColor Green
        }
        else {
            Write-Host '发现以下问题：' -ForegroundColor Yellow
            foreach ($i in $issues) { Write-Host ("  - {0}" -f $i) -ForegroundColor Yellow }
        }
        exit 0
    }

    'gui' {
        Start-Process -FilePath $uv4 -ArgumentList ('"' + $ProjectFile + '"') -WorkingDirectory $MdkDir
        Write-Head '已用 Keil 打开工程'
        Write-Host ("    {0}" -f $ProjectFile)
        exit 0
    }

    'archive' {
        if (-not (Test-Path -LiteralPath $HexFile)) {
            Stop-WithError "还没有 hex 文件，先编译一次：$HexFile"
        }
        $dest = Join-Path $MdkDir ('rt1064_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.hex')
        Copy-Item -LiteralPath $HexFile -Destination $dest -Force
        Write-Head '归档当前 HEX'
        Write-Host ("    源文件: {0}" -f $HexFile)
        Write-Host ("    已保存: {0}" -f $dest)
        exit 0
    }

    { $_ -in 'build', 'rebuild', 'build-flash' } {
        $flag  = if ($Action -eq 'build') { '-b' } else { '-r' }
        $title = if ($Action -eq 'build') { 'Keil 增量编译' } else { 'Keil 全量重新编译' }

        $res = Invoke-Uv4 -Uv4Path $uv4 -Flag $flag -Title $title
        if ($res.Text -notmatch '- 0 Error\(s\)') {
            Show-KnownProblems -Text $res.Text
            Write-Host ''
            Write-Host ("失败: 编译未通过（UV4 退出码 {0}）" -f $res.ExitCode) -ForegroundColor Red
            Write-Host ("      日志: {0}" -f $res.Log)
            exit 1
        }

        Write-Host ''
        Write-Host '成功: 编译通过' -ForegroundColor Green
        if (Test-Path -LiteralPath $HexFile) {
            $item = Get-Item -LiteralPath $HexFile
            Write-Host ("      HEX : {0}" -f $HexFile)
            Write-Host ("      大小: {0:N0} 字节，时间: {1}" -f $item.Length, $item.LastWriteTime)
        }
        if ($res.Text -match "Using Compiler 'V([\d\.]+)'") {
            $used = $Matches[1]
            if ($projCompiler -and ($used -ne $projCompiler)) {
                Write-Diag ("工程记录的是 AC6 {0}，本机实际使用 AC6 {1}；能正常编译就可以忽略。" -f $projCompiler, $used)
            }
        }

        if ($Action -eq 'build-flash') {
            $res = Invoke-Uv4 -Uv4Path $uv4 -Flag '-f' -Title 'Keil 烧录'
            $flashOk = ($res.Text -match 'Programming Done|Verify OK|Flash Load finished') -and ($res.Text -notmatch '(?m)^\s*Error:')
            if (-not $flashOk) {
                Show-KnownProblems -Text $res.Text
                Write-Host ''
                Write-Host ("失败: 烧录未成功（UV4 退出码 {0}）" -f $res.ExitCode) -ForegroundColor Red
                Write-Host ("      日志: {0}" -f $res.Log)
                exit 1
            }
            Write-Host ''
            Write-Host '成功: 烧录完成' -ForegroundColor Green
        }
        exit 0
    }

    'flash' {
        $res = Invoke-Uv4 -Uv4Path $uv4 -Flag '-f' -Title 'Keil 烧录'
        $flashOk = ($res.Text -match 'Programming Done|Verify OK|Flash Load finished') -and ($res.Text -notmatch '(?m)^\s*Error:')
        if (-not $flashOk) {
            Show-KnownProblems -Text $res.Text
            Write-Host ''
            Write-Host ("失败: 烧录未成功（UV4 退出码 {0}）" -f $res.ExitCode) -ForegroundColor Red
            Write-Host ("      日志: {0}" -f $res.Log)
            Write-Host '      检查：调试器是否插好、Keil 里 Options for Target → Debug/Utilities 是否选对 CMSIS-DAP。'
            exit 1
        }
        Write-Host ''
        Write-Host '成功: 烧录完成' -ForegroundColor Green
        exit 0
    }

    'clean' {
        $res = Invoke-Uv4 -Uv4Path $uv4 -Flag '-c' -Title 'Keil 清理'
        if ($res.Text -match '(?m)^\s*Error:|is not supported by Toolchain') {
            Show-KnownProblems -Text $res.Text
            exit 1
        }
        Write-Host ''
        Write-Host '成功: 清理完成' -ForegroundColor Green
        exit 0
    }
}
