@echo off
pushd "%~dp0..\.." || exit /b 1
if not exist flight_records mkdir flight_records
setlocal
set "LOG=flight_records\p47-damping-%RANDOM%-%RANDOM%.csv"
echo Log: %LOG%
python -m src.flight_v2.combined --log "%LOG%"
if errorlevel 1 pause
endlocal
popd
