@echo off
rem Build with DreamSDK (C:\DreamSDK)
rem   build.bat        : build dc_hero.elf and dc_hero.cdi
rem   build.bat clean  : clean
setlocal
set "SDK=C:\DreamSDK"
if not exist "%SDK%\usr\bin\bash.exe" (
    echo DreamSDK was not found at %SDK%.
    exit /b 1
)
set "GOAL=%*"
if "%GOAL%"=="" set "GOAL=all cdi"
cd /d "%~dp0"
set "PATH=%SDK%\usr\bin;%SDK%\mingw64\bin;%PATH%"
"%SDK%\usr\bin\bash.exe" --noprofile --norc -c "export PATH=/opt/toolchains/dc/kos/utils/build_wrappers:$PATH && source /opt/toolchains/dc/kos/environ.sh && make %GOAL%"
exit /b %errorlevel%
