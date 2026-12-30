@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
python -X utf8 -u -m src.flight_v2.lobby --click-once
set "rc=%errorlevel%"
popd
pause
exit /b %rc%
