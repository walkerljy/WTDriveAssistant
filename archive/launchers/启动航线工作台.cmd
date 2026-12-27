@echo off
pushd "%~dp0..\.." || exit /b 1
python -X utf8 -u -m src.flight_v2.planner_server --open
if errorlevel 1 pause
popd
