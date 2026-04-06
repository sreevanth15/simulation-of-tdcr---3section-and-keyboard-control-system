
@echo off
echo === OpenHaptics v3.5.0 confirmed at C:\OpenHaptics\Developer\3.5.0 ===
echo.
echo === Checking HD.dll dependencies ===
dumpbin /dependents "C:\OpenHaptics\Developer\3.5.0\lib\x64\Release\HD.dll" 2>nul || echo dumpbin not available
echo.
echo === Checking Touch Device Driver service ===
sc query "Phantom Device Service" 2>nul
sc query "GeomagicTouch" 2>nul
sc query "Touch" 2>nul
echo.
echo === Checking if Touch is connected ===
dir "C:\Program Files\3D Systems\Touch Device Drivers\" /b
echo.
echo === Python version ===
python --version
python -c "import ctypes; hd=ctypes.CDLL('C:/OpenHaptics/Developer/3.5.0/lib/x64/Release/HD.dll'); print('HD.dll loaded OK via ctypes!')" 2>&1
echo.
pause
