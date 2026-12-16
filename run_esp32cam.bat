@echo off
REM ESP32-CAM CameraWebServer: compile, upload, and open serial monitor
REM Usage: double-click this file, or run from cmd
REM
REM Overrides (optional):
REM   set ESP32_PORT=COMx        before running, or put PORT=COMx in esp32cam.cfg
REM   set ARDUINO_CLI=path       before running to force a specific arduino-cli

setlocal

REM --- Find arduino-cli ---
set "ARDUINO_CLI=%ARDUINO_CLI%"
if not defined ARDUINO_CLI (
  for /f "delims=" %%I in ('where arduino-cli 2^>nul') do (
    set "ARDUINO_CLI=%%I"
    goto :cli_from_path
  )
)
:cli_from_path
if not defined ARDUINO_CLI if exist "%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "ARDUINO_CLI=%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if not defined ARDUINO_CLI if exist "%LOCALAPPDATA%\Programs\arduino-cli\arduino-cli.exe" set "ARDUINO_CLI=%LOCALAPPDATA%\Programs\arduino-cli\arduino-cli.exe"

for %%I in ("%~dp0.") do set "SKETCH=%%~fI"
set "FQBN=esp32:esp32:esp32cam"
set "BAUD=115200"

if not defined ARDUINO_CLI (
  echo [ERROR] arduino-cli not found in PATH, Arduino IDE, or standalone install.
  pause
  exit /b 1
)

REM --- Find serial port ---
set "PORT=%ESP32_PORT%"
if not defined PORT if exist "%~dp0esp32cam.cfg" (
  for /f "usebackq tokens=1,* delims==" %%a in ("%~dp0esp32cam.cfg") do (
    if /i "%%a"=="PORT" set "PORT=%%b"
  )
)
if not defined PORT (
  REM Auto-detect: first serial port from arduino-cli, skipping motherboard COM1
  for /f "usebackq delims=" %%p in (`powershell -NoProfile -Command "& $env:ARDUINO_CLI board list 2>$null | Select-String 'COM[0-9]' | ForEach-Object { ($_ -split '\s+')[0] } | Where-Object { $_ -ne 'COM1' } | Select-Object -First 1"`) do set "PORT=%%p"
)
:port_found
if not defined PORT (
  set "PORT=COM8"
  echo [WARN] No serial port auto-detected. Falling back to COM8.
  echo        Connected ports reported by arduino-cli:
  "%ARDUINO_CLI%" board list
  echo        To override, set ESP32_PORT=COMx or create esp32cam.cfg with PORT=COMx
)

echo Using arduino-cli: %ARDUINO_CLI%
echo Using port:        %PORT%

echo === Step 1/3: Compile ===
"%ARDUINO_CLI%" compile --fqbn %FQBN% "%SKETCH%"
if errorlevel 1 goto :fail

echo.
echo === Step 2/3: Upload to %PORT% ===
"%ARDUINO_CLI%" upload -p %PORT% --fqbn %FQBN% "%SKETCH%"
if errorlevel 1 goto :fail

echo.
echo === Step 3/3: Serial monitor %PORT% @ %BAUD% baud ===
echo (Close this window or press Ctrl+C to exit the monitor)
"%ARDUINO_CLI%" monitor -p %PORT% -c baudrate=%BAUD%
goto :eof

:fail
echo.
echo [ERROR] Failed. Check the board is connected and try again.
pause
exit /b 1
