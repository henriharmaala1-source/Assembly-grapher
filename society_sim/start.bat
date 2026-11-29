@echo off
REM Society Simulator launcher: starts the simulation and opens the dashboard in your browser.
setlocal
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
  echo Virtual environment not found. Follow the setup steps in README.md first:
  echo   py -3.12 -m venv .venv
  echo   .venv\Scripts\python.exe -m pip install -r requirements.txt
  pause
  exit /b 1
)

REM --- Phase 2: local LLM servers (enable once llama.cpp and the models are downloaded) ---
REM start "citizen-llm" /min llama\llama-server.exe -m models\Qwen3-1.7B-Q8_0.gguf --host 127.0.0.1 --port 8081 -ngl 99 -c 8192 -np 8
REM start "gm-llm" /min llama\llama-server.exe -m models\Qwen3-4B-Q4_K_M.gguf --host 127.0.0.1 --port 8082 -ngl 99 -c 8192 -np 4

".venv\Scripts\python.exe" run.py %*
if errorlevel 1 pause
