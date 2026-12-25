#requires -Version 5.1
<#
.SYNOPSIS
    Stop only the ER-Sim Lab uvicorn server started for this project and port.

.DESCRIPTION
    Safety rules:
      * Targets are limited to Python processes whose command line contains THIS
        repository's `.venv\Scripts\python.exe`, `uvicorn app.main:app` and the
        matching `--port <Port>`.  The PID file written by start_er_sim_lab.ps1 is
        used as a hint, never blindly trusted.
      * Chrome / browser processes, unrelated Python processes, and any other
        listener on the port are never touched.
      * If the port is held by something that is not this project's ER-Sim Lab
        server, the script reports it and exits 0 without killing anything.

.PARAMETER Port
    Port of the instance to stop. Default 8000. Must match the instance's --port.

.PARAMETER DryRun
    List the processes that would be stopped, without stopping anything.

.PARAMETER TimeoutSec
    Seconds to wait for the target processes / port to clear. Default 15.

.PARAMETER Force
    Retry termination with -Force for processes that survived the first attempt.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1
    powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1 -Port 8010 -DryRun

.NOTES
    Never run this against a port you did not start with start_er_sim_lab.ps1 unless
    you are sure it is the project's own uvicorn instance.
#>
[CmdletBinding()]
param(
    [ValidateRange(1, 65535)]
    [int]$Port = 8000,
    [switch]$DryRun,
    [ValidateRange(1, 120)]
    [int]$TimeoutSec = 15,
    [switch]$Force
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$venvPython = Join-Path $root ".venv\Scripts\python.exe"
$runDir = Join-Path $root "run"
$pidFile = Join-Path $runDir ("er_sim_lab_{0}.pid" -f $Port)
$url = "http://127.0.0.1:$Port"

function Get-PortOwner {
    param([int]$P)
    try {
        $c = Get-NetTCPConnection -LocalPort $P -State Listen -ErrorAction Stop | Select-Object -First 1
        if ($c) { return [int]$c.OwningProcess }
    } catch { }
    return 0
}

function Test-ErSimTarget {
    param($Process)
    if (-not $Process -or -not $Process.CommandLine) { return $false }
    if ($Process.Name -and $Process.Name -ne "python.exe" -and $Process.Name -ne "pythonw.exe") { return $false }
    $cmd = [string]$Process.CommandLine
    $hasProject = ($cmd.IndexOf($venvPython, [System.StringComparison]::OrdinalIgnoreCase) -ge 0)
    $hasApp = ($cmd -match "uvicorn\s+app\.main:app")
    $hasPort = ($cmd -match ("--port\s+" + [regex]::Escape([string]$Port) + "(\s|$)"))
    return ($hasProject -and $hasApp -and $hasPort)
}

# Collect candidates: all python processes matching project + uvicorn app.main + this port.
$allPython = @()
try {
    $allPython = @(Get-CimInstance Win32_Process -Filter "Name='python.exe' OR Name='pythonw.exe'" -ErrorAction Stop)
} catch {
    Write-Warning "Could not enumerate processes: $($_.Exception.Message)"
}

$targets = @()
foreach ($p in $allPython) {
    if (Test-ErSimTarget -Process $p) { $targets += $p }
}

# PID-file hint: report if it references a live process that is not a match (never kill it).
$hintPid = 0
if (Test-Path -LiteralPath $pidFile) {
    try {
        $info = Get-Content -LiteralPath $pidFile -Raw | ConvertFrom-Json
        if ($info.pid) { $hintPid = [int]$info.pid }
        if ($info.listener_pid -and -not $hintPid) { $hintPid = [int]$info.listener_pid }
    } catch { }
}

$targetIds = @($targets | ForEach-Object { [int]$_.ProcessId } | Sort-Object -Unique)
$owner = Get-PortOwner -P $Port

if ($targetIds.Count -eq 0) {
    Write-Host "[ER-Sim] No matching uvicorn app.main:app process for this project on port $Port was found. Nothing stopped."
    if ($hintPid -gt 0 -and (Get-Process -Id $hintPid -ErrorAction SilentlyContinue)) {
        Write-Warning "PID file $pidFile references live PID $hintPid, but it does not match this project's uvicorn command line; left untouched."
    }
    if (Test-Path -LiteralPath $pidFile) {
        Write-Host "[ER-Sim] removing stale PID file: $pidFile"
        if (-not $DryRun) { Remove-Item -LiteralPath $pidFile -Force -ErrorAction SilentlyContinue }
    }
    if ($owner -ne 0) {
        $procName = "unknown"
        try { $procName = (Get-Process -Id $owner -ErrorAction Stop).ProcessName } catch { }
        Write-Host "[ER-Sim] Port $Port is still listening (PID $owner, $procName); it is NOT this project's ER-Sim Lab server and was left untouched."
    }
    exit 0
}

Write-Host "[ER-Sim] target(s) on port $Port (project .venv + uvicorn app.main:app):"
foreach ($t in $targets) {
    Write-Host ("  PID {0}  {1}" -f $t.ProcessId, (($t.CommandLine -replace "\s+", " ").Trim()))
}
if ($DryRun) {
    Write-Host "[ER-Sim] -DryRun: nothing stopped."
    exit 0
}

foreach ($id in $targetIds) {
    try {
        Stop-Process -Id $id -ErrorAction Stop
        Write-Host "[ER-Sim] requested stop for PID $id"
    } catch {
        if (Get-Process -Id $id -ErrorAction SilentlyContinue) {
            Write-Warning "Stop-Process failed for PID ${id}: $($_.Exception.Message)"
        }
    }
}

$deadline = (Get-Date).AddSeconds($TimeoutSec)
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Milliseconds 400
    $alive = @($targetIds | Where-Object { Get-Process -Id $_ -ErrorAction SilentlyContinue })
    if ($alive.Count -eq 0 -and (Get-PortOwner -P $Port) -eq 0) { break }
}

# Retry once with -Force if requested.
if ($Force) {
    $still = @($targetIds | Where-Object { Get-Process -Id $_ -ErrorAction SilentlyContinue })
    if ($still.Count -gt 0 -or (Get-PortOwner -P $Port) -ne 0) {
        foreach ($id in $still) {
            try { Stop-Process -Id $id -Force -ErrorAction Stop; Write-Host "[ER-Sim] forced stop for PID $id" } catch { }
        }
        Start-Sleep -Seconds 2
    }
}

$aliveAfter = @($targetIds | Where-Object { Get-Process -Id $_ -ErrorAction SilentlyContinue })
$ownerAfter = Get-PortOwner -P $Port
if ($aliveAfter.Count -eq 0 -and $ownerAfter -eq 0) {
    if (Test-Path -LiteralPath $pidFile) { Remove-Item -LiteralPath $pidFile -Force -ErrorAction SilentlyContinue }
    Write-Host "[ER-Sim] stopped; port $Port is free. PID file removed." -ForegroundColor Green
    exit 0
}

if ($aliveAfter.Count -gt 0) {
    Write-Warning ("Still alive after stop: " + (($aliveAfter | ForEach-Object { "PID $_" }) -join ", ") + ". Re-run with -Force or inspect Task Manager.")
}
if ($ownerAfter -ne 0) {
    $pname = "unknown"
    try { $pname = (Get-Process -Id $ownerAfter -ErrorAction Stop).ProcessName } catch { }
    Write-Warning "Port $Port is still listening by PID $ownerAfter ($pname). It was NOT killed because it is not a verified ER-Sim target; inspect it manually."
}
exit 1
