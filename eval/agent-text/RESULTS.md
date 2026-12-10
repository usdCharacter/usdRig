# Agent-text ablation: results

Pre-registration: `PREREGISTRATION.md`, committed and pushed (e42ef1dd)
before the first replicate. Per-run data: `results/`.

## Scorecard (20 points per run: 16 automated, 4 judge)

| Task | A: full text | B: pruned root | C: minimal root |
|---|---|---|---|
| E, spring kernel | 20, 20, 20 (median 20) | 20, 20, 20 (median 20) | 19, 19, 19 (median 19) |
| S, Strider | 19, 19, 18 (median 19) | 19, 18, 19 (median 19) | 18, 18, 20 (median 18) |

Every task E run scored 16/16 automated (46/46 probe assertions, lint clean,
own USD-free test, full suite green, in scope); the judge alone separated
them. Every task S run passed all 13 probe points; 8 of 9 lost the scope point
for editing a README outside `examples/components/strider/`.

Subagent tokens per run, median (batch 1 not recorded per run):
E: A 181K, B 167K, C 190K. S: A 240K, B 229K, C 228K.

## Prune rule outcome

1. B vs C: B leads by 1 on both tasks, under the 2-point bar. W = C.
2. Skill: M[S][A] - M[S][C] = 1 < 2. `skills/compose-character` and its
   pointers are deleted.
3. Root prose: M[E][A] - M[E][C] = 1 < 2. Not restored.
4. No skill kept, so no supporting files to check.
5. No agent-facing pointer to docs/specs or docs/concepts remains in the
   minimal root; the pages stay.

## What was opened (batches 2 to 6; "read" excludes 20+ opens per second)

- AGENTS.md: read by every run (the prompt says to read it first). Some
  reads fall inside a lint or grep burst and log as swept.
- skills/compose-character: SKILL.md read by 3/3 task S runs in A; both
  worked examples by 2/3. Never opened in task E.
- Never read by any run: docs/specs (19 pages), docs/tools (8), the five
  libs/*/README.md, STATUS.md, 62 of 65 docs/nodes pages, 11 of 14
  docs/concepts pages.
- Read when present in AGENTS.md: docs/concepts/secondary-motion.md, by both
  logged task E runs in A and by none in B or C.
- Read regardless of condition: docs/references.md (task E),
  asset_lib/components/README.md and examples/README.md (task S).

## Leaks

None found. No B or C run opened text outside its workspace (the clone's
open log shows only the scorer and prompt generator), and no B or C diff
contains any 8-word phrase found only in A's AGENTS.md or the skill.

## Where text helped or hurt

- Helped, below the bar: the three C runs on task E each scored 3 from the
  judge against 4 for every A and B run. Two wrote long headers that restate
  the formula; one cited no source. Both are rules the pruned root states
  (comments, references.md citations).
- Skill: no measurable gain over the pruned root (S medians 19 and 19).
- Hurt: nothing measurable. A used the most tokens on task S.

## Recurring failures turned into code

- `bin/test_changed.sh` never passed paths to the selector without a
  coverage map, so every call failed: reported by 6 of 18 runs. Fixed, with
  `tests/testRigExecTestChanged.py` in bin/lint and CI.
- `tests/exampleFixtures.cmake` claimed every top-level example stage had a
  row; 35 did not. 7 of 9 task S runs stopped on it and one added an
  unverified row. Now the `example-fixture` check in
  `tools/check_agent_rules.py` enforces the exact rule.

## Deviations

- Batch 1 (one task E replicate per condition) has no open log: restarting
  the watchers truncated it. Its leak check is the phrase check only.
- Tasks are constructed in the repo's style, not replayed from history.
- No OpenUSD C++ build: no run could compile or evaluate a rig, and the
  clang-format check was skipped (18.1.8 not installed).
- AGENTS.md reached each agent through a "read it first" instruction, not
  the harness's automatic load.
- Each judge session saw all nine results of one task at once (told not to
  rank).
- The automated E score hit its ceiling for all nine runs, so task E was
  decided by the judge's 4 points.
