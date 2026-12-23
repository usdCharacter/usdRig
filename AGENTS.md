# Working in usdRig

usdRig is an OpenUSD character-rigging project; RigExec is its evaluation
engine. The root README is the build entry point.

Run `bin/lint` before testing and again before committing; it prints how to
fix each failure. Build and test with `bin/build_rigexec.sh` on a fresh
checkout, then `bin/test_changed.sh --run <changed paths>`. Keep commits
atomic and report the checks you ran.

To build a rig rather than change the engine, read
[docs/guide/agents.md](docs/guide/agents.md) instead.
