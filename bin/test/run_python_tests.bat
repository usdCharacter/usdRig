@echo off
rem Run headless tests\python scripts outside ctest: by default the
rem stage-edit evaluator test, or any tests\python\<name>.py named on the
rem command line. The Windows twin of run_python_tests.sh.
rem
rem Usage: run_python_tests.bat [test_name ...]   (default: all)
setlocal EnableDelayedExpansion
call "%~dp0..\_env.bat"
call "%~dp0..\_require_python.bat"
if errorlevel 1 exit /b 1

rem The native evaluator binding may live in build-python rather than build.
if not defined RIGEXEC_BUILD_DIR (
    if not exist "%_RIGEXEC_BUILD%\python\_rigexec*.pyd" set "PYTHONPATH=%RIG%\build-python\python;%PYTHONPATH%"
)
set "SCHEMA=%_RIGEXEC_BUILD%\usd\rigExecSchema\resources"

set "TESTS=%*"
if not defined TESTS set "TESTS=test_rigexec_stage_edits"

rem Only the tests listed here read argv[1], to Plug-register the generated
rem schema. The rest never touch sys.argv -- they need neither a schema nor a
rem build -- so handing them %SCHEMA% would tell a reader otherwise.
set "SCHEMA_TESTS= test_rigexec_stage_edits "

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
