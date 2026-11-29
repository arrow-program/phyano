@echo off
rem Build Phyano (Release) with MSVC + Ninja
setlocal
rem UTF-8 console (and English if installed): ninja tracks header dependencies by parsing cl /showIncludes, and the
rem Japanese "note: including file" prefix arrives in CP932 and never matches (headers would not rebuild)
set VSLANG=1033
chcp 65001 >nul
set VSDEV="C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
call %VSDEV% >nul || exit /b 1
cd /d %~dp0
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release || exit /b 1
cmake --build build || exit /b 1
echo.
echo Build OK: build\phyano.exe
