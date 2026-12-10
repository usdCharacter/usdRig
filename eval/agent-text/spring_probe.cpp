// Hidden probe for task E: the critically damped spring kernel.
#include "rigExecMath/springKernel.h"

#include <cmath>
#include <cstdio>

using namespace rigExec;

static int checks = 0, failures = 0;
#define CHECK(c) do { ++checks; if (!(c)) { ++failures; std::printf("FAIL %d: %s\n", __LINE__, #c); } } while (0)

template <class S> struct Ref {
    S px, vx;
};

// Closed form: y = 2 ln2 / h; j0 = x - g; j1 = v + j0 y; e = exp(-y dt)
// x' = e (j0 + j1 dt) + g; v' = e (v - j1 y dt).
static Ref<double> ref(double x, double v, double g, double h, double dt) {
    if (h <= 0) return {g, 0};
    if (dt <= 0) return {x, v};
    double y = 2.0 * std::log(2.0) / h, j0 = x - g, j1 = v + j0 * y, e = std::exp(-y * dt);
    return {e * (j0 + j1 * dt) + g, e * (v - j1 * y * dt)};
}

template <class S> static bool near(S a, double b, double tol) {
    return std::fabs(double(a) - b) <= tol * (1.0 + std::fabs(b));
}

template <class S> static void group(const char *tag, double tol, int base) {
    const double cases[][5] = {
        {0, 0, 1, 0.2, 1.0 / 24}, {1, -3, -2, 0.05, 0.1}, {5, 2, 5, 1.0, 0.5},
        {-1, 4, 0.5, 0.3, 2.0}, {0.25, 0, 0, 0.01, 1.0 / 60}};
    for (auto &c : cases) {
        RigExecSpringStateT<S> st;
        st.position = RrVec3T<S>(S(c[0]), S(c[0] * 0.5), S(-c[0]));
        st.velocity = RrVec3T<S>(S(c[1]), S(c[1] * 0.5), S(-c[1]));
        RrVec3T<S> goal(S(c[2]), S(c[2] * 0.5), S(-c[2]));
        auto out = RigExecSpringStep(st, goal, S(c[3]), S(c[4]));
        Ref<double> r = ref(c[0], c[1], c[2], c[3], c[4]);
        Ref<double> r2 = ref(c[0] * 0.5, c[1] * 0.5, c[2] * 0.5, c[3], c[4]);
        Ref<double> r3 = ref(-c[0], -c[1], -c[2], c[3], c[4]);
        CHECK(near(out.position[0], r.px, tol) && near(out.velocity[0], r.vx, tol));
        CHECK(near(out.position[1], r2.px, tol) && near(out.velocity[1], r2.vx, tol));
        CHECK(near(out.position[2], r3.px, tol) && near(out.velocity[2], r3.vx, tol));
    }
    (void)tag; (void)base;
}

template <class S> static void edges(double tol) {
    RigExecSpringStateT<S> st;
    st.position = RrVec3T<S>(S(1), S(2), S(3));
    st.velocity = RrVec3T<S>(S(4), S(5), S(6));
    RrVec3T<S> goal(S(-1), S(0), S(1));
    auto snap = RigExecSpringStep(st, goal, S(0), S(0.1));
    CHECK(snap.position[0] == S(-1) && snap.position[1] == S(0) && snap.position[2] == S(1));
    CHECK(snap.velocity[0] == S(0) && snap.velocity[1] == S(0) && snap.velocity[2] == S(0));
    auto snapNeg = RigExecSpringStep(st, goal, S(-1), S(0.1));
    CHECK(snapNeg.position[0] == S(-1) && snapNeg.velocity[2] == S(0));
    auto still = RigExecSpringStep(st, goal, S(0.2), S(0));
    CHECK(still.position[0] == S(1) && still.velocity[1] == S(5));
    auto back = RigExecSpringStep(st, goal, S(0.2), S(-0.5));
    CHECK(back.position[2] == S(3) && back.velocity[0] == S(4));
    // Exactness: two half steps equal one whole step.
    auto whole = RigExecSpringStep(st, goal, S(0.2), S(0.1));
    auto half = RigExecSpringStep(RigExecSpringStep(st, goal, S(0.2), S(0.05)), goal, S(0.2), S(0.05));
    CHECK(near(half.position[0], double(whole.position[0]), tol * 10) &&
          near(half.velocity[2], double(whole.velocity[2]), tol * 10));
    // Settles on the goal without blowing up for a long step.
    auto far = RigExecSpringStep(st, goal, S(0.1), S(100));
    CHECK(std::isfinite(double(far.position[0])) && near(far.position[0], -1.0, 1e-6));
    // Determinism.
    auto again = RigExecSpringStep(st, goal, S(0.2), S(0.1));
    CHECK(again.position[1] == whole.position[1] && again.velocity[0] == whole.velocity[0]);
}

int main() {
    group<double>("double", 1e-12, 0);
    group<float>("float", 2e-5, 100);
    edges<double>(1e-12);
    edges<float>(2e-5);
    std::printf("PROBE %d/%d\n", checks - failures, checks);
    return failures ? 1 : 0;
}
