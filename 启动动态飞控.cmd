@echo off
pushd "%~dp0"
if not exist flight_records mkdir flight_records
python -X utf8 -u -m src.flight_v2.dynamic_flight --log "flight_records\dynamic-%RANDOM%-%RANDOM%.csv" %*
if errorlevel 1 pause
popd
