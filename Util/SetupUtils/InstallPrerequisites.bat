
@echo off
setlocal EnableDelayedExpansion

set "ninja_version=1.12.1"

set "python_path=python"
set "python_version_default=3.8.10"

rem Visual Studio 2026 components
set "visual_studio_components=Microsoft.VisualStudio.Workload.NativeDesktop Microsoft.VisualStudio.Workload.NativeGame Microsoft.VisualStudio.Workload.ManagedDesktop Microsoft.VisualStudio.Component.Windows10SDK.22621 Microsoft.VisualStudio.Component.VC.CMake.Project Microsoft.Net.Component.4.8.SDK Microsoft.Net.ComponentGroup.4.8.1.DeveloperTools Microsoft.VisualStudio.Component.VC.Llvm.Clang Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset Microsoft.VisualStudio.ComponentGroup.NativeDesktop.Llvm.Clang Microsoft.VisualStudio.Component.VC.14.38.17.8.x86.x64 Microsoft.Component.PythonTools"

rem -- PARSE COMMAND LINE ARGUMENTS --

:parse
if "%~1"=="" (
    goto main
)

echo "%~1" | findstr /B /C:"--python-path=" >nul
if not errorlevel 1 (
    set "python_path=%~1"
    set "python_path=!python_path:--python-path=!"
) else if "%~1"=="--python-path" (
    set "python_path=%~2"
    shift
) else if "%~1"=="-pypath" (
    set "python_path=%~2"
    shift
) else (
    echo Unknown argument "%~1"
    exit /b 1
)

shift
goto parse

rem -- MAIN --

:main

rem -- DETECT VISUAL STUDIO 2026 --

echo.
echo Checking for Visual Studio 2026...

set "vs_root=%PROGRAMFILES%\Microsoft Visual Studio\18"
set "vs_found=false"
set "vs_edition="

for %%E in (Community Professional Enterprise BuildTools) do (
    if exist "!vs_root!\%%E\VC\Auxiliary\Build\vcvars64.bat" (
        set "vs_found=true"
        set "vs_edition=%%E"
        goto vs_detected
    )
)

:vs_detected

if "!vs_found!"=="true" (
    echo Found Visual Studio 2026 !vs_edition!.
    goto end_vs_install
)

echo Visual Studio 2026 not found.
echo Downloading Visual Studio 2026 Community installer...

if not exist "%cd%\Temp" mkdir "%cd%\Temp"

pushd Temp

curl -L -o vs_community.exe https://aka.ms/vs/18/release/vs_community.exe
if errorlevel 1 (
    popd
    echo ERROR: Failed to download Visual Studio 2026.
    exit /b 1
)

echo Installing Visual Studio 2026...

vs_community.exe ^
    --add Microsoft.VisualStudio.Workload.NativeDesktop ^
    --add Microsoft.VisualStudio.Workload.NativeGame ^
    --add Microsoft.VisualStudio.Workload.ManagedDesktop ^
    --add Microsoft.VisualStudio.Component.Windows10SDK.22621 ^
    --add Microsoft.VisualStudio.Component.VC.CMake.Project ^
    --add Microsoft.Net.Component.4.8.SDK ^
    --add Microsoft.Net.ComponentGroup.4.8.1.DeveloperTools ^
    --add Microsoft.VisualStudio.Component.VC.Llvm.Clang ^
    --add Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset ^
    --add Microsoft.VisualStudio.ComponentGroup.NativeDesktop.Llvm.Clang ^
    --add Microsoft.VisualStudio.Component.VC.14.38.17.8.x86.x64 ^
    --add Microsoft.Component.PythonTools ^
    --includeRecommended ^
    --installWhileDownloading ^
    --passive ^
    --wait

if errorlevel 1 (
    popd
    echo ERROR: Visual Studio 2026 installation failed.
    exit /b 1
)

del /f vs_community.exe
popd

rem Verify installation

set "vs_found=false"

for %%E in (Community Professional Enterprise BuildTools) do (
    if exist "%vs_root%\%%E\VC\Auxiliary\Build\vcvars64.bat" (
        set "vs_found=true"
        set "vs_edition=%%E"
        goto vs_install_verified
    )
)

:vs_install_verified

if "!vs_found!"=="false" (
    echo ERROR: Visual Studio 2026 installation could not be verified.
    exit /b 1
)

echo Successfully installed Visual Studio 2026 !vs_edition!.

:end_vs_install

rem -- INSTALL NINJA --

ninja --version >nul 2>nul

if errorlevel 1 (
    echo Could not find Ninja. Downloading...

    curl -L -o "%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\ninja-win.zip" https://github.com/ninja-build/ninja/releases/download/v%ninja_version%/ninja-win.zip || exit /b 1

    powershell -command "Expand-Archive $env:USERPROFILE\AppData\Local\Microsoft\WindowsApps\ninja-win.zip $env:USERPROFILE\AppData\Local\Microsoft\WindowsApps\ninja-win -Force" || exit /b 1

    move "%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\ninja-win\ninja.exe" "%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\ninja.exe" || exit /b 1

    rmdir /s /q "%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\ninja-win"
    del /f "%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\ninja-win.zip"

    echo Installed Ninja %ninja_version%.
) else (
    echo Found Ninja.
)

rem -- INSTALL PYTHON --

%python_path% -V >nul 2>nul

if errorlevel 1 (
    echo Could not find Python. Downloading...
    echo Installing Python %python_version_default%...

    if not exist "%cd%\Temp" mkdir "%cd%\Temp"
    pushd "%cd%\Temp" || exit /b 1
    curl -L -o python-%python_version_default%-amd64.exe https://www.python.org/ftp/python/%python_version_default%/python-%python_version_default%-amd64.exe || (
        popd
        exit /b 1
    )

    python-%python_version_default%-amd64.exe /passive InstallAllUsers=0 TargetDir="%LocalAppData%\Programs\Python\Python38" PrependPath=0 || (
        popd
        exit /b 1
    )

    del python-%python_version_default%-amd64.exe
    popd

    echo Installed Python %python_version_default%.
) else (
    echo Found Python.
)

rem -- INSTALL PYTHON PACKAGES --

%python_path% -m pip install --upgrade pip || exit /b 1

%python_path% -m pip install -r requirements.txt || exit /b 1

echo.
echo All prerequisites installed successfully.

endlocal
exit /b 0

