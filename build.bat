@echo off
rem Builds the FMOD plugin (Win64) and the tools with MSVC. Output goes to build\.
rem FMOD_API: the FMOD Engine "api" folder (FMOD Studio API Windows installer).
setlocal
if "%FMOD_API%"=="" set "FMOD_API=C:\Program Files (x86)\FMOD SoundSystem\FMOD Studio API Windows\api"
if defined VCINSTALLDIR goto :havevc
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`call "%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSDIR=%%i"
call "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
:havevc
cd /d "%~dp0"
if not exist build mkdir build
set CF=/nologo /EHsc /O2 /std:c++17 /W3 /MT /D_CRT_SECURE_NO_WARNINGS /Fobuild\ /Fdbuild\
set CORE=src\ces_synth.cpp src\ces_analysis.cpp

cl %CF% /LD /I"%FMOD_API%\core\inc" src\fmod_carengine.cpp src\ces_synth.cpp /Fe:build\fmod_carengine.dll || exit /b 1
cl %CF% tools\cespack.cpp %CORE% /Fe:build\cespack.exe || exit /b 1
cl %CF% tools\cesrender.cpp %CORE% /Fe:build\cesrender.exe || exit /b 1
cl %CF% /I"%FMOD_API%\core\inc" tools\cesfmod.cpp /Fe:build\cesfmod.exe /link "%FMOD_API%\core\lib\x64\fmod_vc.lib" || exit /b 1
copy /y "%FMOD_API%\core\lib\x64\fmod.dll" build\ >nul
echo built: build\fmod_carengine.dll cespack.exe cesrender.exe cesfmod.exe
