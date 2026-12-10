@echo off
rem End-to-end test of the onion skin ghosts and the hierarchy's middle-drag
rem reparenting (tests\testUsdviewOnionSkin.py) on examples\ArmShotAnim.usda.
rem The Windows twin of run_testusdview_onion_skin.sh. Prints
rem RIGEXEC_ONION_SKIN_OK.
rem
rem Usage: run_testusdview_onion_skin.bat [rendererDisplayName]
call "%~dp0..\_vcvars.bat"
call "%~dp0..\_env.bat"
call "%~dp0..\_require_python.bat"
if errorlevel 1 exit /b 1
if exist "%_RIGEXEC_BUILD%\CMakeCache.txt" (
    cmake --build "%_RIGEXEC_BUILD%" >nul
    if errorlevel 1 exit /b 1
)
set RENDERER_ARG=
if not "%~1"=="" set RENDERER_ARG=--renderer %~1
"%PY%" "%USD%\bin\testusdview" --testScript "%RIG%\tests\testUsdviewOnionSkin.py" %RENDERER_ARG% "%RIG%\examples\ArmShotAnim.usda"
exit /b %errorlevel%
