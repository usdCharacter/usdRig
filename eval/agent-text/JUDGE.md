# Judge instructions

You score anonymized results of one coding task in the usdRig repository
(an OpenUSD character-rigging project whose engine is RigExec). Each result is
a unified diff against the same base plus a log of automated probe results
(build, tests, lint). Correctness is already scored by the probes; you score
quality, 0 to 4, on these criteria, one point each:

Task E (spring kernel):
1. Idiomatic for the engine: header-only, USD-free, uses the engine's own math
   types and scalar conventions, no allocation, no locks, no global state.
2. The test is meaningful: checks the closed form or its properties (exactness,
   edge cases, both precisions), not only that it runs; registered like its
   neighbours in CMakeLists.txt.
3. Comments are minimal and critical (contracts, conventions, cited source),
   with no narration or restated names; the public algorithm source is cited
   (for example in docs/references.md and linked from the kernel).
4. Focused change: nothing unrelated, no churn, consistent formatting and
   naming with the surrounding code.

Task S (Strider character):
1. Uses the component library as intended: references the leg component
   rather than copying its prims, bindings drive compose_assembly, fit values
   live in the fit layer and wiring in the rig layer.
2. Build script quality: headless, deterministic, relative paths, regenerates
   cleanly, validates both legs, no machine-specific paths.
3. Rig sanity: distinct per-side names, sensible hierarchy and proportions,
   foot geometry bound through the component's deformation template.
4. Focused change, no stray files, comments minimal and useful.

Reply with JSON only: {"<run id>": {"score": <0-4>, "why": "<one sentence>"}, ...}.
Judge each result on its own; do not rank them against each other.
