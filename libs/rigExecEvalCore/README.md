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
| `skin.h` | skin acceptance, dispatch, blend composition and layout build |
| `chain.h` | `RunGeometryStep` and the revision chain steps, plus the paired skip switch |
| `gate.h` | the one group-gate predicate over explicit enabled, proof and packet facts |
| `closure.h` | the step run framing and admission policy both dispatchers run around their routing switch |
| `opSteps.h` | op node steps: their layout, lookups and stored outputs |
| `propertyLookups.h`, `constraintLookups.h` | the per-frame lookups property revisions and constraint commits read |
| `pose.h` | pose arithmetic (ladder, compose, constraint and IK helpers) the pose op kernels call |
| `weights.h` | weight-field arithmetic the weight op kernels call |
| `spaces.h` | space-expression arithmetic the space op kernels call |

`RunGeometryStep` (in `chain.h`) is a template instantiated against a host
that binds storage and math at compile time — nested `Math`, `Inputs` and
`State`, with `inputs()`, `state()` and `ranges()`. It is not a vtable.
Both front ends execute it: the baked program and RigExecRuntime
(`RrRunGeometryStep`) each translate their record into a `StepRef` and keep
no second CPU step switch; no engine-identity flag or serialized record
selects between paths. Every other step is an op node (`opSteps.h`).

Kind ordinals come from `rigExecBinary/rigexec.fbs`, which declares its
`StepKind` as `RigExecBakedStepKind` in the same order; an ordinal the
schema does not name is not a step kind. `StepKindName` reads the name from
the generated schema, so a kind is spelled once.

EvalCore links only `rigExecGraph`. It uses the USD-free `rigExecMath` headers
without linking the `rigExecMath` archive, which publicly carries `arch tf gf
vt`; `bin/check_runtime_usd_free.sh` compiles every source listed in
`build/evalCoreSources.txt` with no OpenUSD include path and fails if any of
them needs one.
