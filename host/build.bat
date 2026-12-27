@echo off
cd /d "%~dp0"
set GXX="C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\g++.exe"
%GXX% -O2 -std=c++11 -DUNICODE -D_UNICODE -D_WIN32_WINNT=0x0601 -municode -mwindows -static-libgcc -static-libstdc++ ball_monitor.cpp -o BallMonitor.exe -lcomctl32 -lgdi32 -luser32 -lkernel32 -lws2_32 -lole32 -loleaut32 -luuid -lgdiplus
if errorlevel 1 pause
