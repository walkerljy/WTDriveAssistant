@echo off
pushd "%~dp0"
python -X utf8 -m src.flight_v2.combined
if errorlevel 1 pause
popd
