@echo off
pushd "%~dp0..\.." || exit /b 1
python -m src.flight_v2.combined %*
popd
