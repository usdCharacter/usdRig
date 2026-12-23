@echo off
rem Headless end-to-end test of dragging the skin
rem (tests\testUsdviewTouchDrag.py) on examples\biped\Biped_stack.usda.
rem
rem The arithmetic of a drag is in tests\python\test_touch_drag_model.py.
rem This is what needs the app: that the deformed skin stays under the
rem pointer from any camera, that nothing is authored or selected until the
rem release, that a release is one key and one undo entry, that Escape puts
rem the pose back, that clicks, boxes and gizmo handles still work around
rem it, and that Manip is the gizmo instead. Prints RIGEXEC_TOUCHDRAG_OK.
rem
rem Usage: run_testusdview_touch_drag.bat [stage.usda] [rendererDisplayName]
rem Set TOUCHDRAG_SHOTS=folder to keep frame grabs.
rem
rem No build step, for the reason run_testusdview_touchpose.bat gives.
setlocal EnableDelayedExpansion
call "%~dp0..\_env.bat"
call "%~dp0..\_require_python.bat"
if errorlevel 1 exit /b 1

rem APPENDED, never replaced: _env.bat is the canonical value and points
rem PXR_PLUGINPATH_NAME at the GENERATED schema resources. The TouchPose
rem container is its own plugin directory, registered here the same way
rem launch_usdview.bat registers usdNoodles.
set "PXR_PLUGINPATH_NAME=%PXR_PLUGINPATH_NAME%;%RIG%\plugin\touchPose"
set "PYTHONPATH=%RIG%\plugin\touchPose;%PYTHONPATH%"

set "PXR_PLUGINPATH_NAME=%PXR_PLUGINPATH_NAME%;%RIG%\plugin\shapeEditor"
set "PYTHONPATH=%RIG%\plugin\shapeEditor;%PYTHONPATH%"

rem testusdview `exec`s the script, so it has no __file__ to locate the
rem package from. Supply the package path explicitly.
set "TOUCHPOSE_PLUGIN_DIR=%RIG%\plugin\touchPose"

set "STAGE=%~1"
if not defined STAGE set "STAGE=%RIG%\examples\biped\Biped_stack.usda"
if not exist "%STAGE%" (
    >&2 echo ERROR: stage not found: %STAGE%
    >&2 echo        Pass an existing stage containing RigExecTouchRegions.
    exit /b 1
)

set RENDERER_ARG=
if not "%~2"=="" set RENDERER_ARG=--renderer %~2

"%PY%" "%USD%\bin\testusdview" --testScript "%RIG%\tests\testUsdviewTouchDrag.py" %RENDERER_ARG% "%STAGE%"
exit /b %errorlevel%
