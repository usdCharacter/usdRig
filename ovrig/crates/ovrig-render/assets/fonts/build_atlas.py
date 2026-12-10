"""Builds ovRig's compact Poppins MSDF atlas from the noodles atlas.

Input: noodles' assets/fonts/Poppins-Medium.{json,png} (msdf-atlas-gen output,
4096x4096, 191.625 px per em, distance range one em). Output: the printable
ASCII glyphs repacked at EM px per em with a RANGE px distance range, as raw
RGB8 rows (top row first), and a Rust table of metrics.

Needs Pillow. Run from the repository root:

    python ovrig/crates/ovrig-render/assets/fonts/build_atlas.py \\
        <noodles>/assets/fonts/Poppins-Medium \\
        ovrig/crates/ovrig-render/assets/fonts/poppins_medium_msdf.rgb \\
        ovrig/crates/ovrig-render/src/font_data.rs \\
        ovrig/crates/ovrig-types/src/font_advances.rs

then `cargo fmt --all` in ovrig/.
"""
import json, sys
from PIL import Image
src, out_rgb, out_rs, out_adv = sys.argv[1:5]
EM, RANGE, PAD = 32, 8, 1
meta = json.load(open(src + '.json'))
atlas = Image.open(src + '.png').convert('RGB')
A = meta['atlas']; size = A['size']; old_range = A['distanceRange']; H = A['height']
assert A['yOrigin'] == 'bottom' and A['type'] == 'msdf'
gain = old_range / (RANGE * size / EM)          # steeper field: same shape, shorter range
half_old = old_range / size / 2                 # old padding in em
half_new = RANGE / EM / 2                       # new padding in em
glyphs = {g['unicode']: g for g in meta['glyphs']}
cells, rows = [], []
for code in range(32, 127):
    g = glyphs[code]
    if 'planeBounds' not in g:
        rows.append((code, g['advance'], None)); continue
    p, a = g['planeBounds'], g['atlasBounds']
    # The tight glyph box, then the new padding, in em.
    l, r = p['left'] + half_old - half_new, p['right'] - half_old + half_new
    b, t = p['bottom'] + half_old - half_new, p['top'] - half_old + half_new
    sx = (a['right'] - a['left']) / (p['right'] - p['left'])   # atlas px per em
    box = (a['left'] + (l - p['left']) * sx, H - (a['bottom'] + (t - p['bottom']) * sx),
           a['left'] + (r - p['left']) * sx, H - (a['bottom'] + (b - p['bottom']) * sx))
    w, h = max(1, round((r - l) * EM)), max(1, round((t - b) * EM))
    cell = atlas.resize((w, h), Image.BOX, box=box)
    cell = cell.point(lambda v: max(0, min(255, round((v / 255 - 0.5) * gain * 255 + 127.5))))
    cells.append(cell); rows.append((code, g['advance'], (l, b, r, t, len(cells) - 1)))
W = 512; x = y = PAD; line = 0; places = []
for c in cells:
    if x + c.width + PAD > W: x = PAD; y += line + PAD; line = 0
    places.append((x, y)); x += c.width + PAD; line = max(line, c.height)
Hh = y + line + PAD
out = Image.new('RGB', (W, Hh))
for c, (x, y) in zip(cells, places): out.paste(c, (x, y))
open(out_rgb, 'wb').write(out.tobytes())
with open(out_rs, 'w', newline='\n') as f:
    f.write('// Generated from the noodles Poppins-Medium MSDF atlas by\n// assets/fonts/build_atlas.py. Do not edit by hand.\n\n')
    f.write(f'pub const ATLAS_WIDTH: usize = {W};\npub const ATLAS_HEIGHT: usize = {Hh};\n')
    f.write(f'/// Atlas pixels per em.\npub const EM: f32 = {EM}.0;\n/// The distance range in atlas pixels.\npub const RANGE: f32 = {RANGE}.0;')
    f.write('\n')
    f.write('/// For each of U+0020..U+007E: the plane box in em (left, bottom, right,\n/// top; y up from the baseline) and its top-left corner in the atlas, or\n/// none for a glyph with no ink.\n')
    f.write('pub const GLYPHS: [Option<([f32; 4], [u16; 2])>; 95] = [\n')
    for code, adv, g in rows:
        if g is None: f.write('    None,\n')
        else:
            l, b, r, t, i = g; px, py = places[i]
            f.write(f'    Some(([{l:.5}, {b:.5}, {r:.5}, {t:.5}], [{px}, {py}])),\n')
    f.write('];\n')
with open(out_adv, 'w', newline='\n') as f:
    f.write('// Generated from the noodles Poppins-Medium MSDF atlas by\n// ovrig-render/assets/fonts/build_atlas.py. Do not edit by hand.\n\n')
    f.write('/// The advance of each of U+0020..U+007E, in em.\npub const ADVANCES: [f32; 95] = [\n')
    for i in range(0, 95, 8):
        f.write('    ' + ', '.join(f'{a:.4}' for _, a, _ in rows[i:i + 8]) + ',\n')
    f.write('];\n')
print(W, Hh, len(cells))
