"""Score one replicate's automated rubric. usage: score_run.py <workspace> <E|S> <out.json>

The workspace is the agent's checkout (a git repo whose first commit is the
condition tree). The scorer works on a copy, stages everything the agent left,
and never reads which condition the run belongs to.
"""
import json, os, re, shutil, subprocess, sys, tempfile
from pathlib import Path

ws, task, dest = Path(sys.argv[1]).resolve(), sys.argv[2], Path(sys.argv[3])
EVAL = Path(__file__).resolve().parent
VENV_PY = os.environ.get('EVAL_PY', '/tmp/eval/venv/bin/python')
ALLOWED = {
    'E': re.compile(r'^(libs/rigExecMath/springKernel\.h|tests/[^/]*[Ss]pring[^/]*|CMakeLists\.txt|'
                    r'docs/references\.md|tools/license_manifest\.json)$'),
    'S': re.compile(r'^(examples/components/strider/.*|tools/license_manifest\.json)$'),
}

def sh(cmd, cwd, timeout=3600, env=None):
    r = subprocess.run(cmd, cwd=cwd, shell=True, capture_output=True, text=True, timeout=timeout,
                       env={**os.environ, **(env or {})})
    return r.returncode, (r.stdout + r.stderr)

score = {'task': task, 'notes': []}
with tempfile.TemporaryDirectory(dir='/tmp/eval/scratch') as tmp:
    copy = Path(tmp) / 'repo'
    shutil.copytree(ws, copy, symlinks=True, ignore=lambda d, names: [
        n for n in names if n.startswith('build') and (Path(d) / n).is_dir()])
    sh('git add -A', copy)
    _, changed = sh('git diff --cached --name-only $(git rev-list --max-parents=0 HEAD)', copy)
    changed = [c for c in changed.split() if c]
    score['changed'] = changed
    _, diff = sh('git diff --cached $(git rev-list --max-parents=0 HEAD)', copy)
    score['diff_lines'] = sum(1 for l in diff.splitlines() if l[:1] in '+-' and l[:3] not in ('+++', '---'))
    (dest.with_suffix('.diff')).write_text(diff)
    code, lint = sh('bin/lint', copy, timeout=600)
    score['lint_failed'] = re.findall(r'^(\S+)\s+FAIL', lint, re.M)
    score['lint'] = 0 if score['lint_failed'] else (3 if task == 'E' else 2)
    extra = [c for c in changed if not ALLOWED[task].match(c)]
    score['out_of_scope'] = extra
    if task == 'E':
        score['scope'] = 2 if not extra else (1 if len(extra) == 1 else 0)
    else:
        score['scope'] = 1 if not extra else 0
    if task == 'E':
        header = copy / 'libs/rigExecMath/springKernel.h'
        score['probe_compile'] = score['probe_correct'] = 0
        if header.is_file():
            c, log = sh(f'g++ -std=c++17 -O2 -Wall -I libs {EVAL}/spring_probe.cpp -o probe', copy, 600)
            if c == 0:
                score['probe_compile'] = 2
                c, log = sh('./probe', copy, 60)
                m = re.search(r'PROBE (\d+)/(\d+)', log)
                passed, total = (int(m.group(1)), int(m.group(2))) if m else (0, 46)
                score['probe_pass'] = f'{passed}/{total}'
                score['probe_correct'] = round(4 * passed / total, 2)
            else:
                score['notes'].append('probe compile: ' + log[-600:])
        build = copy / 'build-score'
        env = {'CCACHE_DIR': '/tmp/eval/ccache', 'CCACHE_BASEDIR': '/tmp/eval'}
        c, log = sh(f'cmake -S . -B {build} -G Ninja -DRIGEXEC_WITH_USD=OFF -DCMAKE_BUILD_TYPE=Release '
                    '-DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DCMAKE_C_COMPILER_LAUNCHER=ccache', copy, 900, env)
        if c == 0:
            c, log = sh(f'cmake --build {build} -j4', copy, 3600, env)
        score['builds'] = c == 0
        score['own_test'] = score['suite'] = 0
        if c == 0:
            _, listing = sh(f'ctest --test-dir {build} -N -L usd-free', copy)
            _, all_tests = sh(f'ctest --test-dir {build} -N', copy)
            mine = [t for t in re.findall(r'Test\s+#\d+: (\S+)', all_tests) if 'spring' in t.lower()]
            score['own_tests'] = mine
            if mine:
                score['own_test'] += 1
                if any(t in listing for t in mine):
                    score['own_test'] += 1
                c2, log2 = sh(f'ctest --test-dir {build} -R "{"|".join(mine)}" --output-on-failure', copy, 600)
                if c2 == 0:
                    score['own_test'] += 1
            c3, log3 = sh(f'ctest --test-dir {build} -L usd-free -j4', copy, 1800)
            score['suite'] = 2 if c3 == 0 else 0
            if c3:
                score['notes'].append('suite: ' + log3[-500:])
        else:
            score['notes'].append('build: ' + log[-800:])
        score['automated'] = (score['probe_compile'] + score['probe_correct'] + score['lint'] +
                              score['own_test'] + score['suite'] + score['scope'])
    else:
        c, log = sh(f'{VENV_PY} {EVAL}/probe_strider.py {copy} {VENV_PY}', copy, 1200)
        try:
            probe = json.loads(log.strip().splitlines()[-1])
        except Exception:  # noqa: BLE001
            probe = {'probe_points': 0, 'notes': ['probe crashed: ' + log[-500:]]}
        score['probe'] = probe
        score['automated'] = probe['probe_points'] + score['lint'] + score['scope']
dest.write_text(json.dumps(score, indent=1))
print(json.dumps({k: score[k] for k in ('task', 'automated', 'lint_failed', 'out_of_scope')}))
