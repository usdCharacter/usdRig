import json, re, collections, os, glob
runs = json.load(open('/tmp/eval/results/runmap.json'))['runs']
batches = json.load(open('/tmp/eval/results/runmap.json'))['batches']
def agent_text(rel):
    if not rel.endswith(('.md', '.mdc')): return None
    if rel == 'AGENTS.md': return 'AGENTS.md'
    if rel.startswith('skills/'): return 'skill'
    if rel.startswith('docs/specs/'): return 'spec'
    if rel.startswith('docs/concepts/'): return 'concept'
    if rel.startswith('docs/nodes/'): return 'nodes'
    if '/' not in rel: return 'root-doc'
    return 'other-md'
out = {}
for bi, ids in enumerate(batches, 1):
    try:
        t0 = int(open(f'/tmp/eval/logs/batch{bi}.start').read()); t1 = int(open(f'/tmp/eval/logs/batch{bi}.end').read())
    except FileNotFoundError: continue
    for i in ids:
        logs = glob.glob(f'/tmp/eval/logs/{i}*.open')
        if not logs: out[i] = None; continue
        ev = []
        for lg in logs:
            for line in open(lg):
                ts, p = line.rstrip('\n').split(' ', 1)
                ts = int(ts)
                if t0 <= ts <= t1 + 5: ev.append((ts, p))
        per_sec = collections.Counter(ts for ts, _ in ev)
        root = f'/tmp/eval/ws/{i}/'
        files = {}
        for ts, p in ev:
            if not p.startswith(root): continue
            rel = p[len(root):]
            kind = agent_text(rel)
            if not kind: continue
            mode = 'swept' if per_sec[ts] >= 20 else 'read'
            f = files.setdefault(rel, {'kind': kind, 'read': 0, 'swept': 0})
            f[mode] += 1
        out[i] = files
json.dump(out, open('/tmp/eval/results/opens.json', 'w'), indent=1)
cond = {r['id']: (r['task'], r['cond'], r['rep']) for r in runs}
for i, files in sorted(out.items(), key=lambda kv: cond[kv[0]]):
    t, c, rep = cond[i]
    if files is None: print(t, c, rep, i, 'NO LOG'); continue
    read = sorted(r for r, f in files.items() if f['read'])
    swept = sorted(r for r, f in files.items() if f['swept'] and not f['read'])
    print(t, c, rep, i, 'READ:', read)
    print('     swept-only:', len(swept), sorted(set(f['kind'] for r, f in files.items() if f['swept'] and not f['read'])))
