// How a tool that opened stages ends.
#ifndef RIGEXEC_TOOLS_END_PROCESS_H
#define RIGEXEC_TOOLS_END_PROCESS_H

#include <cstdio>
#include <cstdlib>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace rigExec {

/// Writes out the C streams and ends the process with \p status, for the end
/// of main, when the tool's own objects are gone. On Windows a return from
/// main ends every other thread first and then has OpenUSD's static objects
/// free their layers, which hands work to one of those threads and now and
/// then waits for it for ever.
inline int
RigExecEndProcess(int status)
{
    std::fflush(nullptr);
#ifdef _WIN32
    TerminateProcess(GetCurrentProcess(), UINT(status));
#endif
    return status;
}

} // namespace rigExec

#endif // RIGEXEC_TOOLS_END_PROCESS_H
