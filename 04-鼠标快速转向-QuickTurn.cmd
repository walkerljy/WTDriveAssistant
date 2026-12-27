@echo off
setlocal
title WTDriveAssistant - QuickTurn
pushd "%~dp0" || exit /b 1
python -X utf8 -m src.flight_v2 --quick-turn %*
set "rc=%errorlevel%"
if not "%rc%"=="0" pause
popd
exit /b %rc%
