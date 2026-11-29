@echo off
REM Society Simulator: double-click to run. The first run sets everything up automatically.
setlocal
cd /d "%~dp0"

set "NEED_SETUP=0"
if not exist ".venv\Scripts\python.exe" set "NEED_SETUP=1"
if "%NEED_SETUP%"=="0" (
  fc /b "requirements.txt" ".venv\requirements.installed.txt" >/dev/null 2>&1
  if errorlevel 1 set "NEED_SETUP=1"
)
if "%NEED_SETUP%"=="1" (
  echo First run: setting up Python and packages. This takes a minute or two...
  powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup.ps1"
  if errorlevel 1 (
    echo.
    echo Setup did not finish. See the messages above.
    pause
    exit /b 1
  )
)

REM --- Phase 2: local LLM servers (enabled once llama.cpp and the models are set up) ---
REM start "citizen-llm" /min llama\llama-server.exe -m models\Qwen3-1.7B-Q8_0.gguf --host 127.0.0.1 --port 8081 -ngl 99 -c 8192 -np 8
REM start "gm-llm" /min llama\llama-server.exe -m models\Qwen3-4B-Q4_K_M.gguf --host 127.0.0.1 --port 8082 -ngl 99 -c 8192 -np 4

echo Starting Society Simulator... your browser will open. Close this window to stop.
".venv\Scripts\python.exe" run.py %*
if errorlevel 1 pause
