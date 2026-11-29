# One-time setup for Society Simulator (called automatically by start.bat).
# Finds Python 3.10-3.14 (installs Python 3.12 with winget if none is found),
# creates the .venv folder and installs the Python packages. Safe to run again.

# Native tools (pip, winget) write warnings to stderr; check exit codes instead of stopping on them.
$ErrorActionPreference = "Continue"
Set-Location -LiteralPath $PSScriptRoot

function Get-PythonVersion([string]$exe, [string[]]$pyArgs) {
    try {
        $out = & $exe @pyArgs -c "import sys; print('%d.%d' % sys.version_info[:2])" 2>$null
        if ($LASTEXITCODE -eq 0 -and $out -match '^3\.(\d+)$') {
            $minor = [int]$Matches[1]
            if ($minor -ge 10 -and $minor -le 14) { return $out.Trim() }
        }
    } catch { }
    return $null
}

function Find-Python {
    $candidates = @(
        @{ exe = "py"; args = @("-3.12") },
        @{ exe = "py"; args = @("-3.13") },
        @{ exe = "py"; args = @("-3.11") },
        @{ exe = "py"; args = @("-3") },
        @{ exe = "python"; args = @() },
        @{ exe = "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe"; args = @() },
        @{ exe = "$env:LOCALAPPDATA\Programs\Python\Python313\python.exe"; args = @() },
        @{ exe = "$env:LOCALAPPDATA\Programs\Python\Python311\python.exe"; args = @() },
        @{ exe = "$env:ProgramFiles\Python312\python.exe"; args = @() },
        @{ exe = "$env:ProgramFiles\Python313\python.exe"; args = @() }
    )
    foreach ($c in $candidates) {
        $v = Get-PythonVersion $c.exe $c.args
        if ($v) { return $c }
    }
    return $null
}

Write-Host ""
Write-Host "=== Society Simulator setup ===" -ForegroundColor Cyan

# 1. Remove a broken virtual environment (for example after Python was uninstalled)
$venvPy = Join-Path $PSScriptRoot ".venv\Scripts\python.exe"
if ((Test-Path $venvPy) -and -not (Get-PythonVersion $venvPy @())) {
    Write-Host "Existing .venv is broken, recreating it..."
    Remove-Item -Recurse -Force (Join-Path $PSScriptRoot ".venv")
}

# 2. Find or install Python
if (-not (Test-Path $venvPy)) {
    $py = Find-Python
    if (-not $py) {
        if (Get-Command winget -ErrorAction SilentlyContinue) {
            Write-Host "Python 3.10+ not found. Installing Python 3.12 with winget (one time, about a minute)..." -ForegroundColor Yellow
            & winget install -e --id Python.Python.3.12 --scope user --silent --accept-package-agreements --accept-source-agreements
            $py = Find-Python
            if (-not $py) {
                & winget install -e --id Python.Python.3.12 --silent --accept-package-agreements --accept-source-agreements
                $py = Find-Python
            }
        }
    }
    if (-not $py) {
        Write-Host ""
        Write-Host "Could not find or install Python automatically." -ForegroundColor Red
        Write-Host "Please install Python 3.12 from https://www.python.org/downloads/ (tick 'Add python.exe to PATH'),"
        Write-Host "then double-click start.bat again."
        Start-Process "https://www.python.org/downloads/"
        exit 1
    }
    $ver = Get-PythonVersion $py.exe $py.args
    Write-Host "Using Python $ver ($($py.exe) $($py.args -join ' '))"

    # 3. Create the virtual environment
    Write-Host "Creating virtual environment in .venv ..."
    & $py.exe @($py.args) -m venv .venv
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path $venvPy)) {
        Write-Host "Failed to create the virtual environment." -ForegroundColor Red
        exit 1
    }
}

# 4. Install packages
Write-Host "Installing Python packages (needs internet this one time)..."
& $venvPy -m pip install --upgrade pip --disable-pip-version-check --quiet
& $venvPy -m pip install -r requirements.txt --disable-pip-version-check
if ($LASTEXITCODE -ne 0) {
    Write-Host "Package installation failed. Check your internet connection and run start.bat again." -ForegroundColor Red
    exit 1
}
Copy-Item -Force requirements.txt (Join-Path $PSScriptRoot ".venv\requirements.installed.txt")

Write-Host "Setup complete." -ForegroundColor Green
exit 0
