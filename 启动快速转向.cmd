@echo off
pushd "%~dp0" || exit /b 1
python -X utf8 -m src.flight_v2 --quick-turn %*
if errorlevel 1 pause
popd
