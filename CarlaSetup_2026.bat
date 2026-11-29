
@echo off
setlocal EnableDelayedExpansion

set "skip_prerequisites=false"
set "launch=false"
set "interactive=false"
set "build_carla=false"
set "python_path=python"
set "python_root="

rem -- PARSE COMMAND LINE ARGUMENTS --

:parse
if "%~1"=="" (
    goto main
)

if "%~1"=="--interactive" (
    set "interactive=true"
) else if "%~1"=="-i" (
    set "interactive=true"
) else if "%~1"=="--skip-prerequisites" (
    set "skip_prerequisites=true"
) else if "%~1"=="-p" (
    set "skip_prerequisites=true"
) else if "%~1"=="--build-carla" (
    set "build_carla=true"
) else if "%~1"=="--launch" (
    set "launch=true"
) else if "%~1"=="-l" (
    set "launch=true"
) else (
    echo "%~1" | findstr /B /C:"--python-root=" >nul
    if not errorlevel 1 (
        set "python_root=%~1"
        set "python_root=!python_root:--python-root=!"
    ) else if "%~1"=="--python-root" (
        set "python_root=%~2"
        shift
    ) else if "%~1"=="-pyroot" (
        set "python_root=%~2"
        shift
    ) else (
        echo Unknown argument "%~1"
        exit /b 1
    )
)

shift
goto parse

rem -- MAIN --

:main

for %%I in ("%~dp0.") do set "CARLA_ROOT=%%~fI"
pushd "%CARLA_ROOT%" || exit /b 1

if not "%python_root%"=="" (
    set "python_path=%python_root%\python.exe"
) else (
    python -c "import sys" >nul 2>&1
    if not errorlevel 1 (
        for /f "delims=" %%P in ('python -c "import sys; print(sys.prefix)"') do set "python_root=%%P"
        set "python_path=!python_root!\python.exe"
    ) else if "%skip_prerequisites%"=="false" (
        rem Let InstallPrerequisites install Python 3.8, then use its known path.
        set "python_root=%LOCALAPPDATA%\Programs\Python\Python38"
        set "python_path=%python_root%\python.exe"
    ) else (
        echo ERROR: Python is unavailable. Rerun without --skip-prerequisites.
        exit /b 1
    )
)

rem -- PREREQUISITES INSTALL STEP --

if "%skip_prerequisites%"=="false" (
    echo Installing prerequisites...
    call Util/SetupUtils/InstallPrerequisites.bat --python-path "%python_path%" || exit /b 1
) else (
    echo Skipping prerequisites install step.
)

rem -- CLONE CONTENT --

if exist "%cd%\Unreal\CarlaUnreal\Content\Carla" (
    echo Found CARLA content.
) else (
    echo Could not find CARLA content. Downloading...

    mkdir "%cd%\Unreal\CarlaUnreal\Content"

    git ^
        -C "%cd%\Unreal\CarlaUnreal\Content" ^
        clone ^
        -b ue58-dev-carla ^
        https://bitbucket.org/carla-simulator/carla-content.git ^
        Carla ^
    || exit /b 1
)

rem -- DETECT VISUAL STUDIO 2026 ONLY --

echo.
echo Detecting Visual Studio 2026...

set "VS_ROOT=%PROGRAMFILES%\Microsoft Visual Studio\18"
set "vs_env_bat="
set "vs_edition="

for %%E in (Community Professional Enterprise BuildTools) do (
    if exist "!VS_ROOT!\%%E\VC\Auxiliary\Build\vcvars64.bat" (
        set "vs_env_bat=!VS_ROOT!\%%E\VC\Auxiliary\Build\vcvars64.bat"
        set "vs_edition=%%E"
        goto vs_found
    )
)

echo ERROR: Visual Studio 2026 was not found.
echo Expected installation directory:
echo %VS_ROOT%
echo.
echo Install Visual Studio 2026 with Desktop development with C++.
exit /b 1

:vs_found

echo Found Visual Studio 2026 !vs_edition!.
echo Activating x64 Native Tools environment...

call "!vs_env_bat!" || (
    echo ERROR: Failed to activate Visual Studio 2026.
    exit /b 1
)

rem VS installs CMake beside the IDE; add it explicitly to PATH.
set "VS_CMAKE_BIN=!VS_ROOT!\!vs_edition!\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin"
if exist "!VS_CMAKE_BIN!\cmake.exe" set "PATH=!VS_CMAKE_BIN!;!PATH!"
where cmake >nul 2>&1 || (
    echo ERROR: CMake was not found. Install the Visual Studio CMake component.
    exit /b 1
)

rem -- VERIFY VISUAL STUDIO 2026 COMPILER --

echo.
echo Verifying Visual Studio 2026 compiler...

where cl >nul 2>&1
if errorlevel 1 (
    echo ERROR: MSVC compiler cl.exe was not found.
    exit /b 1
)

where msbuild >nul 2>&1
if errorlevel 1 (
    echo ERROR: MSBuild.exe was not found.
    exit /b 1
)

for /f "delims=" %%I in ('where cl') do (
    set "CL_PATH=%%I"
    goto cl_verified
)

:cl_verified

echo Compiler:
echo !CL_PATH!

set "CL_VS18=!CL_PATH:\Microsoft Visual Studio\18\=!"
if /I "!CL_VS18!"=="!CL_PATH!" (
    echo ERROR: Compiler is not from Visual Studio 2026.
    exit /b 1
)

for /f "delims=" %%I in ('where msbuild') do (
    set "MSBUILD_PATH=%%I"
    goto msbuild_verified
)

:msbuild_verified

echo MSBuild:
echo !MSBUILD_PATH!

set "MSBUILD_VS18=!MSBUILD_PATH:\Microsoft Visual Studio\18\=!"
if /I "!MSBUILD_VS18!"=="!MSBUILD_PATH!" (
    echo ERROR: MSBuild is not from Visual Studio 2026.
    exit /b 1
)

echo.
echo Visual Studio 2026 successfully verified.

echo.
echo Visual Studio compiler path verified.

rem -- DOWNLOAD + BUILD UNREAL ENGINE --

if defined CARLA_UNREAL_ENGINE_PATH (
    if exist "%CARLA_UNREAL_ENGINE_PATH%" (
        echo Found Unreal Engine 5 at "%CARLA_UNREAL_ENGINE_PATH%".
        goto unreal_found
    )
)

if exist "..\UnrealEngine5_carla" (
    echo Found CARLA Unreal Engine at %cd%\..\UnrealEngine5_carla.

    for %%I in ("..\UnrealEngine5_carla") do (
        set "CARLA_UNREAL_ENGINE_PATH=%%~fI"
    )

    goto unreal_found
)

echo ERROR: CARLA Unreal Engine was not found at "%CARLA_UNREAL_ENGINE_PATH%".
echo Set CARLA_UNREAL_ENGINE_PATH to the existing UE 5.8 fork and rerun.
echo This setup file will not clone or rebuild Unreal Engine.
exit /b 1

:unreal_found

rem -- VERIFY UNREAL ENGINE PATH --

if not defined CARLA_UNREAL_ENGINE_PATH (
    echo ERROR: CARLA_UNREAL_ENGINE_PATH is not defined.
    exit /b 1
)

if not exist "%CARLA_UNREAL_ENGINE_PATH%\Engine\Build\BatchFiles\Build.bat" (
    echo ERROR: Invalid Unreal Engine path:
    echo %CARLA_UNREAL_ENGINE_PATH%
    exit /b 1
)

echo.
echo Using Unreal Engine:
echo %CARLA_UNREAL_ENGINE_PATH%

rem -- BUILD CARLA --

echo.
echo Configuring the CARLA CMake project...

cmake ^
    -G Ninja ^
    -S "%CARLA_ROOT%" ^
    -B "%CARLA_ROOT%\Build\Setup2026" ^
    --toolchain="%CARLA_ROOT%\CMake\Toolchain.cmake" ^
    -DPython_ROOT_DIR="%python_root%" ^
    -DPython3_ROOT_DIR="%python_root%" ^
    -DPython_EXECUTABLE="%python_path%" ^
    -DPython3_EXECUTABLE="%python_path%" ^
    -DCMAKE_BUILD_TYPE=Release ^
    -DCMAKE_TRY_COMPILE_CONFIGURATION=Release ^
    -DCARLA_UNREAL_ENGINE_PATH="%CARLA_UNREAL_ENGINE_PATH%" || exit /b 1

set "CARLA_TEMP=%CARLA_ROOT%\Build\Setup2026\Temp"
if not exist "%CARLA_TEMP%" mkdir "%CARLA_TEMP%"
set "TEMP=%CARLA_TEMP%"
set "TMP=%CARLA_TEMP%"

echo.
if "%launch%"=="true" if "%build_carla%"=="false" (
    echo ERROR: --launch may build Unreal targets. Use it only with --build-carla.
    exit /b 1
)

if "%build_carla%"=="true" (
    echo Building CARLA Unreal targets as explicitly requested...
    cmake --build "%CARLA_ROOT%\Build\Setup2026" || exit /b 1
) else (
    echo Skipping CARLA Unreal build; building only the Python API target.
)

echo.
echo Installing Python API...

cmake --build "%CARLA_ROOT%\Build\Setup2026" --target carla-python-api-install || exit /b 1

echo CARLA Python API build+install succeeded.

rem -- POST-BUILD STEPS --

if "%launch%"=="true" (
    echo Launching Carla Unreal Editor...
    cmake --build "%CARLA_ROOT%\Build\Setup2026" --target launch || exit /b 1
)

echo.
echo CARLA setup completed successfully using Visual Studio 2026.

popd
endlocal
exit /b 0














