@echo off
pushd "%~dp0"
python src\flight_recorder.py --guide %*
if errorlevel 1 pause
popd
