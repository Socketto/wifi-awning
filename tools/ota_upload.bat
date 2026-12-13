@echo off
setlocal
py -3 "%~dp0ota_upload.py" %*
set "RESULT=%ERRORLEVEL%"
if not "%RESULT%"=="0" (
    echo.
    echo Deploy non riuscito. Codice: %RESULT%
    pause
)
exit /b %RESULT%