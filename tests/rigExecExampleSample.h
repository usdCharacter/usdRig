// The example sample that pull requests run.
//
// The slow suites spend almost all of their time on the biped character
// (biped/*.usda): its stages take tens of seconds each where the numbered
// tour and the other small examples take well under one. On pull requests CI
// sets RIGEXEC_EXAMPLE_SAMPLE=1, and the suites run every small example and
// skip the biped cases; the verify_binary entry for biped/Biped_anim.usda
// still bakes, plays and compares the biped on every pull request. Nightly
// and pushes to main leave the variable unset and run every example, so no
// case is dropped, only moved off the pull request.
//
// A skipped case prints one line, so a log shows what the sample left out.
#ifndef RIGEXEC_TEST_EXAMPLE_SAMPLE_H
#define RIGEXEC_TEST_EXAMPLE_SAMPLE_H

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

/// True when RIGEXEC_EXAMPLE_SAMPLE is set to anything but "" or "0".
inline bool
RigExecExampleSampling()
{
    const char *value = std::getenv("RIGEXEC_EXAMPLE_SAMPLE");
    return value && *value && std::strcmp(value, "0") != 0;
}

/// True when the sample skips \p stage (a path relative to examples/ or a
/// full path): a biped stage while RIGEXEC_EXAMPLE_SAMPLE is set. Prints
/// the skip, naming \p what when it is given.
inline bool
RigExecSampledOut(const std::string &stage, const char *what = nullptr)
{
    if (!RigExecExampleSampling() ||
        stage.find("biped/") == std::string::npos) {
        return false;
    }
    std::printf("example sample: skipping %s%s%s (the full sweep runs "
                "nightly and on main)\n",
                what ? what : "", what ? " on " : "", stage.c_str());
    return true;
}

#endif // RIGEXEC_TEST_EXAMPLE_SAMPLE_H
