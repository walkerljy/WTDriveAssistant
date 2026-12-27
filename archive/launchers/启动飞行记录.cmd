@echo off
pushd "%~dp0..\.." || exit /b 1
python src\flight_recorder.py %*
if errorlevel 1 pause
popd
