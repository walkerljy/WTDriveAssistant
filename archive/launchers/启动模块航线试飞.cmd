@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
if not exist flight_records mkdir flight_records
python -X utf8 -u -m src.flight_v2.modular_flight --log "flight_records\modular-%RANDOM%-%RANDOM%.csv" %*
set "rc=%errorlevel%"
if not "%rc%"=="0" pause
popd
exit /b %rc%
