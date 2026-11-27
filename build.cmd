@echo off
setlocal
cd /d "%~dp0"
set "ROUNDABOUT_ZIG=%~1"
if not defined ROUNDABOUT_ZIG set "ROUNDABOUT_ZIG=zig.exe"
if not exist build mkdir build
set "ZIG_LOCAL_CACHE_DIR=%CD%\build\zig-cache"
set "ZIG_GLOBAL_CACHE_DIR=%CD%\build\zig-global-cache"
"%ROUNDABOUT_ZIG%" c++ -target x86_64-windows-gnu -std=c++17 -O2 -Wall -Wextra -Werror -shared -s src\EasyRoundabouts.cpp -o build\EasyRoundabouts.dll
if errorlevel 1 exit /b 1
"%ROUNDABOUT_ZIG%" c++ -target x86_64-windows-gnu -std=c++17 -O2 -Wall -Wextra -Werror -UNDEBUG tests\ArcSmoke.cpp -o build\ArcSmoke.exe
if errorlevel 1 exit /b 1
build\ArcSmoke.exe
if errorlevel 1 exit /b 1
if "%~2"=="" exit /b 0
"%ROUNDABOUT_ZIG%" c++ -target x86_64-windows-gnu -std=c++17 -O2 -Wall -Wextra -Werror -UNDEBUG tests\NativeCompatibility.cpp -o build\NativeCompatibility.exe
if errorlevel 1 exit /b 1
build\NativeCompatibility.exe "%~2"
exit /b %errorlevel%
