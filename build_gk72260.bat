@echo off
setlocal

rem Ensure this runs from project root when launched from cmd or Explorer
cd /d "%~dp0"

set "JOBS=%NUMBER_OF_PROCESSORS%"
if "%JOBS%"=="" set "JOBS=1"

echo [BUILD] Detected logical processors: %JOBS%
echo [BUILD] make GK72260 -j%JOBS%
make GK72260 -j%JOBS%
set "BUILD_RC=%ERRORLEVEL%"

if not "%BUILD_RC%"=="0" (
    echo.
    echo [BUILD] Failed with exit code %BUILD_RC%
) else (
    echo.
    echo [BUILD] Success
)

exit /b %BUILD_RC%
