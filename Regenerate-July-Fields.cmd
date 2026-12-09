@echo off
setlocal
set "PYTHONNOUSERSITE=1"
py -3.14 -u "%~dp0Scripts\july_fields\regenerate.py" %*
exit /b %errorlevel%
