@echo off
title WTDriveAssistant - D
setlocal
pushd "%~dp0" || exit /b 1
if not exist flight_records mkdir flight_records
python -X utf8 -u -m src.flight_v2.air_record --log "flight_records\ground-air-%RANDOM%-%RANDOM%.csv" %*
set "rc=%errorlevel%"
if not "%rc%"=="0" pause
popd
exit /b %rc%
