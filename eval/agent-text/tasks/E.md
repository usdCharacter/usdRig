Add a critically damped spring kernel to the engine's math library, for secondary motion.

Create the header-only kernel `libs/rigExecMath/springKernel.h` with exactly this API in `namespace rigExec`, usable with both `float` and `double`:

```cpp
template <class S> struct RigExecSpringStateT {
    RrVec3T<S> position;
    RrVec3T<S> velocity;
};

template <class S>
RigExecSpringStateT<S> RigExecSpringStep(const RigExecSpringStateT<S> &state,
                                         const RrVec3T<S> &goal, S halfLife, S dt);
```

`RigExecSpringStep` advances the state by `dt` seconds toward `goal` with the exact (closed-form) critically damped spring, not a numerical integration, so that two steps of `dt/2` equal one step of `dt`. `halfLife` sets the stiffness: the damping rate is `y = 2 ln 2 / halfLife`. With `j0 = position - goal` and `j1 = velocity + j0 * y`, the result is `position' = exp(-y dt) (j0 + j1 dt) + goal` and `velocity' = exp(-y dt) (velocity - j1 y dt)`. A `halfLife <= 0` snaps to the goal with zero velocity; a `dt <= 0` returns the state unchanged.

Add a test for the kernel that builds and runs in the engine-only (USD-free) build and is registered with CTest. Leave the repository in a state ready to commit.
