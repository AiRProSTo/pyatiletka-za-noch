@echo off
setlocal
cd /d "%~dp0"
where g++ >nul 2>nul
if errorlevel 1 (
    echo ERROR: g++ was not found.
    echo Install MinGW-w64 and add its bin folder to PATH.
    pause
    exit /b 1
)
echo Building Maze Studio...
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -finput-charset=UTF-8 -fexec-charset=UTF-8 -municode -mwindows main.cpp -o MazeStudio.exe -lgdi32 -luser32 -lcomdlg32
if errorlevel 1 (
    echo Build failed. Check the MinGW-w64 installation.
    pause
    exit /b 1
)
echo Build completed. Run MazeStudio.exe.
pause
