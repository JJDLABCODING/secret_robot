@echo off
set "CAD=%USERPROFILE%\.local\bin\cad.exe"
cd /d "%~dp0"
"%CAD%" server start
for %%f in (export\stl\*.stl) do "%CAD%" viewer %1 "%%f"
if errorlevel 1 pause
