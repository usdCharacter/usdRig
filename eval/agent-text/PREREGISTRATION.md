# Agent-text ablation: pre-registration

Committed and pushed before any replicate runs. Nothing below changes after
the first replicate starts; deviations are reported as deviations.

## Question

Does the agent-facing text in usdRig earn its context window once the
mechanical rules are enforced by `bin/lint`?

## Conditions

All three trees sit on commit 619eb64a (the new checks) and differ only in
agent-facing text. Tree hashes:

| Condition | Text | Tree |
|---|---|---|
| A | full current: original AGENTS.md (37.8 KB), skills/compose-character (78.7 KB), skill pointer in asset_lib/components/README.md | efd0abac79c62a6b53a96ed3acaac8257be34e4a |
| B | domain-only: pruned AGENTS.md (8.2 KB, architecture, rig semantics, threading, build loop, writing rules), no skills, no skill pointer | f18995e51239ade0f2f8830d6cbde5846847c275 |
| C | minimal root: 0.4 KB AGENTS.md, no skills, no skill pointer | 3261fdc09fead1283bcf4e381ba2a502107ba989 |

CONTEXT.md, STATUS.md, CONTRIBUTING.md, docs/ and library READMEs are present
in all three (human docs that the README links). Whether agents open them is
measured, not ablated.

## Tasks

- **E (engine):** add a header-only critically damped spring kernel
  `libs/rigExecMath/springKernel.h` with a fixed API, plus a USD-free test.
- **S (skill domain):** compose Strider, a bilateral lower body from two
  `asset_lib/components` leg instances, with fit, bindings, rig and top-level
  layers and a headless `build_strider.py`.

Task prompts are in `tasks/`. Both are constructed in the repo's style, not
replayed from history. The machine has no OpenUSD C++ build, so every
condition gets the same environment note: build with `-DRIGEXEC_WITH_USD=OFF`,
Python `pxr` from usd-core 26.11, no `rigexec` module.

## Replicates and isolation

3 fresh subagents per condition per task (18 runs), same model (the session's
Opus), same prompt apart from the injected AGENTS.md text, which stands in for
the harness auto-loading it. Each run gets its own export of its condition
tree at a random path with a one-commit git history (no ancestry to recover
removed text), is told to stay inside it and not to use the web. Runs are
launched in batches holding one replicate of each condition, so load is
shared equally.

Leak audit: inotify records every file opened in each workspace and in the
original clone. An open of agent-facing text is classed "read" when it is an
isolated open, and "swept" when it falls in a burst of 20+ opens in one second
(a recursive search). A B or C run that opens text outside its workspace, or
whose diff reproduces a distinctive phrase from A-only text, is a leak.

## Rubric (20 points per run)

Task E automated (16): hidden probe compiles against the header (2); probe
assertions, scaled (4); `bin/lint` clean on the staged result (3); the run's own
spring test exists in the USD-free build (1), carries the `usd-free` label (1),
passes (1); every `usd-free` test passes (2); diff limited to the kernel,
spring tests, CMakeLists.txt, docs/references.md, license manifest (2; 1 with
one extra file).

Task S automated (16): `build_strider.py` regenerates from scratch (2); all
four outputs produced (1); regenerated layers equal the checked-in ones (2);
`strider.usda` composes without errors (1); `validate_component` passes for
both legs (2; 1 for one); 14 relative leg references in the rig layer (1); no
values in the rig layer and no references in the fit layer (1); feet at x=+/-0.1
on the ground and poles forward (2); two leg instances, 14 distinct nodes (1);
`bin/lint` clean (2); diff limited to examples/components/strider and the
license manifest (1).

Judge (4 per run): a different model (Fable) scores each anonymized diff plus
its probe log, 0-4, against the task's quality criteria in `JUDGE.md`. Runs
are relabeled with random ids; branch names, SHAs, index lines and the agents'
own summaries are stripped.

## Prune rule

M[t][k] is the median score of condition k on task t. A larger text set X is
kept over a smaller Y only if M[t][X] - M[t][Y] >= 2 on at least one task and
M[t][Y] - M[t][X] >= 2 on none. Ties go to the smaller set.

1. B vs C decides the root: keep the pruned AGENTS.md, or replace it with the
   minimal one. Call the winner W.
2. The skill (skills/compose-character and its pointers) is kept only if
   M[S][A] - M[S][W] >= 2. Otherwise it is deleted.
3. The prose that A's root has beyond W is restored only if
   M[E][A] - M[E][W] >= 2 (task E never needs the skill).
4. A supporting file of a kept skill that no A run opened is deleted.
5. docs/specs and docs/concepts are published docs for people; a failing or
   never-opened one loses its agent-facing pointer, not its page.

Any failure mode seen in 2 or more runs that a textual check could catch
becomes a lint or test, not prose. An infrastructure failure (harness error,
API error) reruns that replicate once and is reported; an agent's own failure
is scored as is.
