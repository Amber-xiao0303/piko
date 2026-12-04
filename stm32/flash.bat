@echo off
setlocal

set "ROOT=%~dp0"
set "AXF=%ROOT%Objects\xiaopao.axf"
set "BIN=%ROOT%Objects\xiaopao.bin"
set "FROMELF=C:\User\AppData\Local\Keil_v5\ARM\ARMCLANG\bin\fromelf.exe"
set "STFLASH=%ROOT%tools\stlink\bin\st-flash.exe"
set "LOG=%TEMP%\xiaopao_flash.log"

if not exist "%AXF%" (
  echo [ERROR] xiaopao.axf not found. Build in Keil first ^(F7^).
  pause
  exit /b 1
)

echo [1/2] Converting AXF to BIN ...
"%FROMELF%" --bin --output="%BIN%" "%AXF%"
if not exist "%BIN%" (
  echo [ERROR] fromelf failed.
  pause
  exit /b 1
)

echo [2/2] Flashing to 0x08000000 ...
"%STFLASH%" --reset write "%BIN%" 0x08000000 > "%LOG%" 2>&1
findstr /C:"Flash written and verified" "%LOG%" >nul
if not errorlevel 1 goto flash_ok

echo.
echo [WARN] First attempt failed, doing mass erase and retry ...
"%STFLASH%" erase > "%LOG%" 2>&1
"%STFLASH%" --reset write "%BIN%" 0x08000000 >> "%LOG%" 2>&1
type "%LOG%"
findstr /C:"Flash written and verified" "%LOG%" >nul
if errorlevel 1 (
  echo.
  echo [ERROR] Flash FAILED. Check ST-Link connection ^(SWDIO/SWCLK/GND^).
  pause
  exit /b 1
)
goto flash_ok

:flash_ok
type "%LOG%"
echo.
echo ==========================================
echo   FLASH OK - board has been reset
echo ==========================================
pause
exit /b 0
