@echo off
rem Launch the demo on Flycast
cd /d "%~dp0"
if not exist dc_hero.elf call build.bat
if not exist dc_hero.elf exit /b 1
start "" "C:\flycast\flycast.exe" "%~dp0dc_hero.elf"
