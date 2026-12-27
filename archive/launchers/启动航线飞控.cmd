@echo off
pushd "%~dp0..\.." || exit /b 1
if not exist flight_records mkdir flight_records
python -X utf8 -u -m src.flight_v2.autopilot --route --log "flight_records\route-%RANDOM%-%RANDOM%.csv"
if errorlevel 1 pause
popd
