@echo off
rem testusdview: the Shape Editor's Shapes tab lists, edits, sculpts and
rem paints weights with the mouse, live, on the session layer.
rem The Windows twin of run_testusdview_shapes.sh.
rem
rem Usage: run_testusdview_shapes.bat [renderer]
call "%~dp0..\_vcvars.bat"
call "%~dp0..\_env.bat"
call "%~dp0..\_require_python.bat"
if errorlevel 1 exit /b 1
if exist "%_RIGEXEC_BUILD%\CMakeCache.txt" (
    cmake --build "%_RIGEXEC_BUILD%" >nul
    if errorlevel 1 exit /b 1
)
set "PXR_PLUGINPATH_NAME=%PXR_PLUGINPATH_NAME%;%RIG%\plugin\shapeEditor"
set "PYTHONPATH=%RIG%\plugin\shapeEditor;%PYTHONPATH%"
set RENDERER_ARG=
if not "%~1"=="" set RENDERER_ARG=--renderer %~1
"%PY%" "%USD%\bin\testusdview" --testScript "%RIG%\tests\testUsdviewShapeSculpt.py" %RENDERER_ARG% "%RIG%\examples\posed_shapes\PosedShapes.usda"
exit /b %errorlevel%
