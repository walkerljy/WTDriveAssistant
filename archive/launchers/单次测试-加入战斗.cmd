@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
python -X utf8 -u -m src.flight_v2.battle_join --click-once
set "rc=%errorlevel%"
popd
pause
exit /b %rc%
