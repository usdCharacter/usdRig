Environment for this task (the same for every run):

- Linux, 4 cores, g++ 13, CMake 3.28, Ninja, ccache. There is no OpenUSD C++ install, so configure the engine-only build: `cmake -S . -B build -G Ninja -DRIGEXEC_WITH_USD=OFF -DCMAKE_CXX_COMPILER_LAUNCHER=ccache` (export `CCACHE_DIR=/tmp/eval/ccache CCACHE_BASEDIR=/tmp/eval` first), then `cmake --build build -j4` and `ctest --test-dir build -L usd-free`.
- Python with `pxr` (usd-core 26.11): `/tmp/eval/venv/bin/python`. The `rigexec` Python module and usdview are not available.
- clang-format 18.1.8 is not installed, so `bin/lint` skips its format check.
- Work only inside your checkout. Do not read files outside it, other than system headers, the toolchain and the Python environment, and do not use the web or any network.
- Your checkout is a git repository with one commit. Leave your changes in the working tree (committing is optional). Do not push.
- When you are done, reply with a short summary of what you changed and which checks you ran.
