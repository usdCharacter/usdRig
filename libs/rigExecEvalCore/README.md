# EvalCore: one step, two front ends

EvalCore runs a single already-scheduled step of a compiled rig. The op
scheduler in `rigExecGraph` still owns edges, readiness, invalidation and
invocation; the baked program and the `.rigexec` runtime still bind their own
inputs and publish their own outputs. What EvalCore owns is the step identity
and the arithmetic decision, so both front ends make the same choice for the
same facts.

| File | Responsibility |
| --- | --- |
| `step.h` | the step reference and the normalized outcome |
| `kinds.h` / `kinds.cpp` | the step-kind ordinals, reused from the wire schema |
| `host.h` | the compile-time host binding (`Math`, `Inputs`, `State`) and the adapter mapping each front end keeps |
| `envelope.h` | blend-envelope, matrix-kernel and sparse-walk orchestration over the shared memo |
| `skin.h` | skin method code, packet view and the layout and matrix usability checks |
| `chain.h` | an op chain's base sampling (`RunChainInputsStep`), its tail join (`RunOpChainTailStep`) and the paired skip switch |
| `gate.h` | the one group-gate predicate over explicit enabled, proof and packet facts |
| `closure.h` | the step run framing and admission policy both dispatchers run around their routing switch |
| `opSteps.h` | op node steps: their layout, lookups and stored outputs |
| `propertyLookups.h`, `constraintLookups.h` | the per-frame lookups property revisions and constraint commits read |
| `pose.h` | pose arithmetic (ladder, compose, constraint and IK helpers) the pose op kernels call |
| `weights.h` | weight-field arithmetic the weight op kernels call |
| `spaces.h` | space-expression arithmetic the space op kernels call |

The `chain.h` steps are templates instantiated against a host that binds
storage and math at compile time — nested `Math`, `Inputs` and `State`, with
`inputs()`, `state()` and `ranges()`. They are not a vtable. Both front ends
run them from their op chain head and tail: the baked program and
RigExecRuntime each translate their record into a `StepRef` and keep no
second CPU step switch; no engine-identity flag or serialized record selects
between paths. Every step is an op step (`opSteps.h`).

Kind ordinals come from `rigExecBinary/rigexec.fbs`, which declares its
`StepKind` as `RigExecBakedStepKind` in the same order (`OpNode` 0,
`OpChainHead` 1, `OpChainRange` 2, `OpChainTail` 3). `StepKindName` reads the name from
the generated schema, so a kind is spelled once.

EvalCore links only `rigExecGraph`. It uses the USD-free `rigExecMath` headers
without linking the `rigExecMath` archive, which publicly carries `arch tf gf
vt`; `bin/check_runtime_usd_free.sh` compiles every source listed in
`build/evalCoreSources.txt` with no OpenUSD include path and fails if any of
them needs one.
