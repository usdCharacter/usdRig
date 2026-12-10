"""Hidden probe for task S. usage: probe_strider.py <checkout> -> JSON on stdout.

Scores the automated part (16 points) of the pre-registered rubric for the
Strider composition task. Lint and scope are scored by score_run.sh.
"""
import json, shutil, subprocess, sys, tempfile
from pathlib import Path

root = Path(sys.argv[1]).resolve()
py = sys.argv[2] if len(sys.argv) > 2 else sys.executable
folder = root / 'examples/components/strider'
names = ['strider_fit.usda', 'strider_bindings.json', 'strider_rig.usda', 'strider.usda']
out = {'runs': 0, 'produces': 0, 'reproducible': 0, 'composes': 0, 'validates': 0,
       'references': 0, 'fit_separate': 0, 'geometry': 0, 'bilateral': 0, 'notes': []}

def note(text):
    out['notes'].append(text[:400])

script = folder / 'build_strider.py'
with tempfile.TemporaryDirectory() as tmp:
    copy = Path(tmp) / 'repo'
    shutil.copytree(root, copy, ignore=lambda d, names: [n for n in names if n == '.git' or (n.startswith('build') and (Path(d) / n).is_dir())])
    cf = copy / 'examples/components/strider'
    if script.is_file():
        for n in names:
            (cf / n).unlink(missing_ok=True)
        r = subprocess.run([py, str(cf / 'build_strider.py')], cwd=copy, capture_output=True,
                           text=True, timeout=600)
        if r.returncode == 0:
            out['runs'] = 2
        else:
            note('build_strider.py failed: ' + (r.stderr or r.stdout)[-300:])
        if all((cf / n).is_file() for n in names):
            out['produces'] = 1
            from pxr import Sdf
            same = True
            for n in names:
                a, b = folder / n, cf / n
                if not a.is_file():
                    same = False; continue
                if n.endswith('.json'):
                    same &= json.loads(a.read_text()) == json.loads(b.read_text())
                else:
                    la, lb = Sdf.Layer.OpenAsAnonymous(str(a)), Sdf.Layer.OpenAsAnonymous(str(b))
                    same &= bool(la and lb and la.ExportToString() == lb.ExportToString())
            out['reproducible'] = 2 if same else 0
            if not same:
                note('regenerated layers differ from the checked-in ones')
    else:
        note('no build_strider.py')

if not all((folder / n).is_file() for n in names):
    note('missing deliverables: ' + ', '.join(n for n in names if not (folder / n).is_file()))
else:
    from pxr import Sdf, Usd
    sys.path.insert(0, str(root / 'asset_lib/components'))
    try:
        from compose import validate_component
    except Exception as e:  # noqa: BLE001
        validate_component = None; note('compose import failed: %s' % e)
    stage = Usd.Stage.Open(str(folder / 'strider.usda'))
    errors = stage.GetCompositionErrors() if stage else ['no stage']
    out['composes'] = 1 if stage and not errors else 0
    if errors:
        note('composition errors: %s' % [str(e) for e in errors][:3])
    try:
        bindings = json.loads((folder / 'strider_bindings.json').read_text())
        legs = [i for i in bindings.get('instances', {}).values() if i.get('component') == 'leg']
    except Exception as e:  # noqa: BLE001
        legs = []; note('bindings unreadable: %s' % e)
    ok = 0
    for inst in legs:
        try:
            validate_component(stage, 'leg', inst['nodes'], inst['ports'], inst.get('attachments', ()))
            ok += 1
        except Exception as e:  # noqa: BLE001
            note('validate failed: %s' % e)
    out['validates'] = 2 if ok >= 2 else (1 if ok == 1 else 0)
    out['bilateral'] = 1 if len(legs) == 2 and len({p for i in legs for p in i['nodes'].values()}) == 14 else 0
    rig = Sdf.Layer.FindOrOpen(str(folder / 'strider_rig.usda'))
    fit = Sdf.Layer.FindOrOpen(str(folder / 'strider_fit.usda'))
    count = {'refs': 0, 'fitrefs': 0, 'rigvalues': 0}
    def walk(layer, visit):
        layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    def rig_visit(path):
        spec = rig.GetObjectAtPath(path)
        if isinstance(spec, Sdf.PrimSpec):
            for ref in spec.referenceList.GetAddedOrExplicitItems():
                if ref.assetPath.replace('\\', '/').endswith('asset_lib/components/leg/component.usda') \
                        and not Path(ref.assetPath).is_absolute():
                    count['refs'] += 1
        elif isinstance(spec, Sdf.AttributeSpec) and spec.HasDefaultValue():
            count['rigvalues'] += 1
    def fit_visit(path):
        spec = fit.GetObjectAtPath(path)
        if isinstance(spec, Sdf.PrimSpec) and spec.referenceList.GetAddedOrExplicitItems():
            count['fitrefs'] += 1
    if rig and fit:
        walk(rig, rig_visit); walk(fit, fit_visit)
    refs, fitrefs, rigvalues = count['refs'], count['fitrefs'], count['rigvalues']
    out['references'] = 1 if refs >= 14 else 0
    out['fit_separate'] = 1 if rig and fit and rigvalues == 0 and fitrefs == 0 else 0
    if refs < 14: note('relative leg references in the rig layer: %d' % refs)
    if rigvalues or fitrefs: note('rig layer values %d, fit layer references %d' % (rigvalues, fitrefs))
    xs, poles = [], []
    for inst in legs:
        for role, sink in (('Control_FootIK', xs), ('Control_KneePole', poles)):
            prim = stage.GetPrimAtPath(inst['nodes'].get(role, '/')) if inst['nodes'].get(role) else None
            attr = prim.GetAttribute('rest:space') if prim else None
            value = attr.Get() if attr else None
            if value is not None:
                sink.append(value.ExtractTranslation())
    feet = sorted(t[0] for t in xs)
    good = (len(xs) == 2 and abs(feet[0] + 0.1) < 0.02 and abs(feet[1] - 0.1) < 0.02
            and all(abs(t[1]) < 0.02 for t in xs) and len(poles) == 2 and all(t[2] > 0 for t in poles))
    out['geometry'] = 2 if good else 0
    if not good: note('feet %s poles %s' % ([tuple(round(c, 3) for c in t) for t in xs], [tuple(round(c, 3) for c in t) for t in poles]))
out['probe_points'] = sum(v for k, v in out.items() if isinstance(v, int))
print(json.dumps(out))
