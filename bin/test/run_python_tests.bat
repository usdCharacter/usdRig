@echo off
rem Headless tests for the usdview plugin modules (undo stack, gizmo
rem math, gizmo screen helpers, the layer-opinion and composition-arc
rem authoring models, and the Assistant panel, which imports Qt on the
rem offscreen platform). The Windows twin of run_python_tests.sh.
rem
rem These need no build and no display; ctest runs the same files, so this is
rem the quick loop while editing a plugin module.
rem
rem Usage: run_python_tests.bat [test_name ...]   (default: all)
setlocal EnableDelayedExpansion
call "%~dp0..\_env.bat"
call "%~dp0..\_require_python.bat"
if errorlevel 1 exit /b 1

rem The native evaluator binding is optional (built in build-python, not
rem build); test_gizmo_math compares against it when importable.
if not defined RIGEXEC_BUILD_DIR (
    if not exist "%_RIGEXEC_BUILD%\python\_rigexec*.pyd" set "PYTHONPATH=%RIG%\build-python\python;%PYTHONPATH%"
)
set "SCHEMA=%_RIGEXEC_BUILD%\usd\rigExecSchema\resources"

set "TESTS=%*"
if not defined TESTS set "TESTS=test_rigexec_undo test_gizmo_math test_gizmo_screen test_gizmo_frames test_gizmo_rotation test_gizmo_targets test_gizmo_model test_gizmo_settings test_gizmo_drag test_gizmo_snap test_viewcube_math test_rigexec_stage_edits test_graph_model test_graph_editor_model test_volume_weight_model test_graph_screen test_layer_opinions_model test_path_spelling test_composition_arcs_model test_gizmo_preview test_touchpose_model test_touch_drag_model test_gizmo_marquee test_picker_scene test_picker_hover_model test_marking_menu_model test_marking_menu_ui test_pip_picker test_picker_layout test_imaging_handle test_session_state test_editor_extension test_timeline_model test_timeline_keys_model test_playblast_model test_assistant test_assistant_panel_undo test_anim_layer_math test_anim_layer_model"

rem Only the tests listed here read argv[1], to Plug-register the generated
rem schema. The rest never touch sys.argv -- they need neither a schema nor a
rem build -- so handing them %SCHEMA% would tell a reader otherwise.
set "SCHEMA_TESTS= test_rigexec_undo test_gizmo_math test_gizmo_frames test_gizmo_targets test_volume_weight_model test_rigexec_stage_edits test_graph_model test_picker_scene test_pip_picker test_picker_layout "

for %%T in (%TESTS%) do (
    echo == %%T
    echo !SCHEMA_TESTS! | findstr /c:" %%T " >nul
    if errorlevel 1 (
        "%PY%" "%RIG%\tests\python\%%T.py"
    ) else (
        "%PY%" "%RIG%\tests\python\%%T.py" "%SCHEMA%"
    )
    if errorlevel 1 (
        >&2 echo FAILED: %%T
        exit /b 1
    )
)
exit /b 0
