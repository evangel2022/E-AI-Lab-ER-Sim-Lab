#requires -Version 5.1
<#
.SYNOPSIS
    Start the ER-Sim Lab backend (FastAPI + MuJoCo) on 127.0.0.1 using the project .venv.

.DESCRIPTION
    Launches `python -m uvicorn app.main:app --host 127.0.0.1 --port <Port>` from the
    repository root, in the background by default.  The PID and logs are written under
    run/.  The script never stops or restarts unrelated processes: if the port is
    already used by something that is not a healthy ER-Sim Lab server, it stops with
    an error instead of taking over the port.

    Background mode prints the URL and returns; use scripts\stop_er_sim_lab.ps1 to stop
    it.  Use -Foreground to run uvicorn in the current console (Ctrl+C to stop).

.PARAMETER Port
    TCP port on 127.0.0.1. Default 8000.  Other ports are supported (e.g. 8010) and
    get their own run/er_sim_lab_<port>.pid and log files.

.PARAMETER Foreground
    Run uvicorn attached to this console instead of returning immediately.

.PARAMETER TimeoutSec
    Seconds to wait for /api/health after launching in background mode. Default 60.

.PARAMETER BuildWeb
    If web/dist/index.html is missing, run `npm ci` (when web/node_modules is absent)
    and `npm run build` before starting.  Requires Node.js/npm on PATH.

.PARAMETER OpenBrowser
    Open the default browser at the printed URL once the server is healthy.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1
    powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1 -Port 8010 -OpenBrowser

.NOTES
    Local-only server: binds 127.0.0.1 (not exposed to the LAN). No authentication.
#>
[CmdletBinding()]
param(
    [ValidateRange(1, 65535)]
    [int]$Port = 8000,

    [switch]$Foreground,
    [ValidateRange(5, 600)]
    [int]$TimeoutSec = 60,
    [switch]$BuildWeb,
    [switch]$OpenBrowser
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$python = Join-Path $root ".venv\Scripts\python.exe"
$mainPy = Join-Path $root "app\main.py"
$runDir = Join-Path $root "run"
$pidFile = Join-Path $runDir ("er_sim_lab_{0}.pid" -f $Port)
$outLog = Join-Path $runDir ("er_sim_lab_{0}.out.log" -f $Port)
$errLog = Join-Path $runDir ("er_sim_lab_{0}.err.log" -f $Port)
$url = "http://127.0.0.1:$Port"

function Get-ErSimHealth {
    param([string]$BaseUrl, [int]$TimeoutSec = 2)
    try {
        $h = Invoke-RestMethod -Uri "$BaseUrl/api/health" -TimeoutSec $TimeoutSec -ErrorAction Stop
        if ($h -and $h.physics -eq "MuJoCo" -and $h.scenarios) { return $h }
    } catch { }
    return $null
}

function Get-PortOwner {
    param([int]$P)
    try {
        $c = Get-NetTCPConnection -LocalPort $P -State Listen -ErrorAction Stop | Select-Object -First 1
        if ($c) { return [int]$c.OwningProcess }
    } catch { }
    return 0
}

function Test-IsProjectServer {
    # NOTE: do not name parameters $ProcessId or $P / locals $p here - Windows
    # PowerShell variables are case-insensitive and $ProcessId collides with an
    # automatic variable; $p would overwrite the [int]$P port parameter.
    param([int]$TargetPid, [int]$TargetPort)
    if (-not $TargetPid) { return $false }
    try {
        $proc = Get-CimInstance Win32_Process -Filter ("ProcessId={0}" -f $TargetPid) -ErrorAction Stop
    } catch { return $false }
    if (-not $proc -or -not $proc.CommandLine) { return $false }
    $cmd = [string]$proc.CommandLine
    $venv = Join-Path $root ".venv\Scripts\python.exe"
    $hasProject = ($cmd.IndexOf($venv, [System.StringComparison]::OrdinalIgnoreCase) -ge 0)
    $hasApp = ($cmd -match "uvicorn\s+app\.main:app")
    $hasPort = ($cmd -match ("--port\s+" + [regex]::Escape([string]$TargetPort) + "(\s|$)"))
    return ($hasProject -and $hasApp -and $hasPort)
}

Write-Host "[ER-Sim] root: $root"
if (-not (Test-Path -LiteralPath $mainPy)) { throw "Cannot find app\main.py under $root. Run this script from the repository/package." }
if (-not (Test-Path -LiteralPath $python)) {
    throw "Missing project virtual environment: $python`nCreate it from the repository root with:`n  py -3.14 -m venv .venv`n  .\.venv\Scripts\python.exe -m pip install -r requirements.txt"
}

# --- already running? -------------------------------------------------------
$owner = Get-PortOwner -P $Port
$health = Get-ErSimHealth -BaseUrl $url -TimeoutSec 3
if ($health -and (Test-IsProjectServer -TargetPid $owner -TargetPort $Port)) {
    Write-Host "[ER-Sim] already running at $url (PID $owner; $(@($health.scenarios).Count) scenarios)."
    if (Test-Path -LiteralPath $pidFile) { Write-Host "[ER-Sim] PID file: $pidFile" }
    if ($OpenBrowser) { Start-Process $url | Out-Null }
    exit 0
}
if ($owner -ne 0) {
    throw "Port $Port is already in use by PID $owner, which is not a healthy ER-Sim Lab server for this project. It was left untouched. Pick another port, e.g. -Port 8010, or stop that process yourself."
}

# --- optional web build -----------------------------------------------------
$distIndex = Join-Path $root "web\dist\index.html"
if ($BuildWeb -and -not (Test-Path -LiteralPath $distIndex)) {
    $npm = Get-Command npm -ErrorAction SilentlyContinue
    if (-not $npm) { throw "-BuildWeb requested but npm was not found on PATH. Install Node.js 26 / npm 11 or obtain the prebuilt web/dist." }
    Push-Location (Join-Path $root "web")
    try {
        if (-not (Test-Path -LiteralPath (Join-Path $root "web\node_modules"))) {
            Write-Host "[ER-Sim] installing web dependencies (npm ci)..."
            & npm ci
            if ($LASTEXITCODE -ne 0) { throw "npm ci failed (exit $LASTEXITCODE)" }
        }
        Write-Host "[ER-Sim] building web bundle (npm run build)..."
        & npm run build
        if ($LASTEXITCODE -ne 0) { throw "npm run build failed (exit $LASTEXITCODE)" }
    } finally { Pop-Location }
}
if (-not (Test-Path -LiteralPath $distIndex)) {
    Write-Warning "web\dist\index.html not found: the server will start in API-only mode (GET / returns JSON). Build the UI with 'cd web; npm ci; npm run build' (or re-run with -BuildWeb)."
}

# --- start ------------------------------------------------------------------
New-Item -ItemType Directory -Force -Path $runDir | Out-Null
$uvArgs = @("-m", "uvicorn", "app.main:app", "--host", "127.0.0.1", "--port", "$Port", "--log-level", "info")

if ($Foreground) {
    Write-Host "[ER-Sim] starting in foreground at $url (Ctrl+C to stop)..."
    Push-Location $root
    try { & $python @uvArgs } finally { Pop-Location }
    exit $LASTEXITCODE
}

# Remove a stale PID file (process is gone or not ours).
if (Test-Path -LiteralPath $pidFile) {
    try {
        $old = Get-Content -LiteralPath $pidFile -Raw | ConvertFrom-Json
        $oldPid = [int]$old.pid
        if ($oldPid -gt 0 -and (Get-Process -Id $oldPid -ErrorAction SilentlyContinue) -and (Test-IsProjectServer -TargetPid $oldPid -TargetPort $Port)) {
            throw "A tracked ER-Sim Lab process (PID $oldPid) exists for port $Port but did not answer /api/health. Inspect $outLog / $errLog, or run scripts\stop_er_sim_lab.ps1 -Port $Port."
        }
    } catch {
        if ($_.Exception.Message -like "A tracked ER-Sim Lab process*") { throw }
    }
    Remove-Item -LiteralPath $pidFile -Force -ErrorAction SilentlyContinue
}

Write-Host "[ER-Sim] launching uvicorn on $url ..."
$proc = Start-Process -FilePath $python -ArgumentList $uvArgs -WorkingDirectory $root -WindowStyle Hidden -PassThru `
    -RedirectStandardOutput $outLog -RedirectStandardError $errLog

# --- health wait ------------------------------------------------------------
$deadline = (Get-Date).AddSeconds($TimeoutSec)
$h = $null
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Milliseconds 500
    if ($proc.HasExited) { break }
    $h = Get-ErSimHealth -BaseUrl $url -TimeoutSec 2
    if ($h) { break }
}

if (-not $h) {
    $alive = -not $proc.HasExited
    Write-Host "[ER-Sim] ERROR: server did not become healthy within $TimeoutSec s (launcher PID $($proc.Id), alive=$alive)." -ForegroundColor Red
    Write-Host "--- last stdout ($outLog) ---"
    if (Test-Path -LiteralPath $outLog) { Get-Content -LiteralPath $outLog -Tail 25 }
    Write-Host "--- last stderr ($errLog) ---"
    if (Test-Path -LiteralPath $errLog) { Get-Content -LiteralPath $errLog -Tail 25 }
    if ($alive) {
        Write-Host "The process is still running. Inspect the logs, then stop only this instance with: scripts\stop_er_sim_lab.ps1 -Port $Port"
        exit 1
    }
    exit 1
}

# The listening process may be a child of the venv launcher; record both.
$ownerPid = Get-PortOwner -P $Port
$info = [ordered]@{
    port          = $Port
    url           = $url
    pid           = $proc.Id
    listener_pid  = if ($ownerPid -ne 0) { $ownerPid } else { $proc.Id }
    started_at    = (Get-Date).ToString("o")
    root          = $root
    python        = $python
    stdout_log    = $outLog
    stderr_log    = $errLog
    command       = "`"$python`" " + ($uvArgs -join " ")
}
$info | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $pidFile -Encoding UTF8

Write-Host ""
Write-Host "[ER-Sim] running at $url" -ForegroundColor Green
Write-Host "[ER-Sim] PID $($proc.Id) (listener PID $ownerPid); scenarios: $(@($h.scenarios).Count) [$(@($h.scenarios) -join ', ')]"
Write-Host "[ER-Sim] logs: $outLog"
Write-Host "[ER-Sim] stop: powershell -ExecutionPolicy Bypass -File `"$root\scripts\stop_er_sim_lab.ps1`" -Port $Port"
if ($OpenBrowser) { Start-Process $url | Out-Null }
exit 0
