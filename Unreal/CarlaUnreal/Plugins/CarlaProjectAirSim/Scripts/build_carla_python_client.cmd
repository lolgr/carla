@echo off
call "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64
if errorlevel 1 exit /b %errorlevel%

"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe" --build "C:\CarlaAirsim\carla\Unreal\CarlaUnreal\Plugins\CarlaProjectAirSim\Saved\CarlaPythonVs2026Build" --config Release --parallel 8 --verbose
