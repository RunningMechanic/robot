@echo off
REM ESP32-CAM CameraWebServer: compile, upload, and open serial monitor
REM Usage: double-click this file, or run from cmd

setlocal

set "ARDUINO_CLI=%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
for %%I in ("%~dp0.") do set "SKETCH=%%~fI"
set "FQBN=esp32:esp32:esp32cam"
set "PORT=COM8"
set "BAUD=115200"

if not exist "%ARDUINO_CLI%" (
  echo [ERROR] arduino-cli not found: %ARDUINO_CLI%
  echo Install Arduino IDE 2.x first.
  pause
  exit /b 1
)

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
echo [ERROR] Failed. Check the board is connected on %PORT% and try again.
pause
exit /b 1
