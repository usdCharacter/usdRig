#!/usr/bin/env python3
"""Writes the single-layer schema usdGenSchema reads: schema.usda with its
generatedOps.usda sublayer folded in. usdGenSchema generates only the classes
of the layer it is given, so each `over "Name"` in schema.usda that names a
generated class becomes that class, keeping the over's metadata (the
customData usdGenSchema needs); a generated class without an over is
appended. Run by bin/gen_schema.sh and bin/gen_schema.bat; pxr is not
imported.

Usage: compose_schema.py SCHEMA OUT
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from schema_report import _closing  # noqa: E402

GENERATED = "generatedOps.usda"
SUBLAYER = re.compile(r"[ \t]*@(?:\./)?" + re.escape(GENERATED) + r"@,?\n")
CLASS = re.compile(r'^class\s+\w+\s+"(\w+)"\s*', re.M)
OVER = re.compile(r'^over\s+"(\w+)"\s*', re.M)


def blocks(text, pattern):
    """name -> (start, metadata end, end, metadata text) for each spec."""
    out = {}
    for m in pattern.finditer(text):
        i, meta = m.end(), ""
        if text[i] == "(":
            j = _closing(text, i)
            meta, i = text[i + 1:j - 1], j
        end = _closing(text, text.index("{", i))
        if m.group(1) in out:
            raise ValueError("%s is defined twice" % m.group(1))
        out[m.group(1)] = (m.start(), i, end, meta)
    return out


def compose(schema_text, generated_text):
    generated = blocks(generated_text, CLASS)
    hand = blocks(schema_text, CLASS)
    both = sorted(set(generated) & set(hand))
    if both:
        raise ValueError("schema.usda defines generated class %s; keep only "
                         "an over of it there" % both[0])
    overs = blocks(schema_text, OVER)
    out, last = [], 0
    for name, (start, _, end, meta) in sorted(overs.items(),
                                             key=lambda item: item[1][0]):
        if name not in generated:
            continue
        g_start, g_meta_end, g_end, g_meta = generated[name]
        lines = g_meta.split("\n")
        at = 1 + next((k for k, line in enumerate(lines[1:])
                       if line.strip().startswith("inherits")), -1)
        lines[at + 1:at + 1] = [meta.strip("\n")]
        head = generated_text[g_start:generated_text.index("(", g_start)]
        out.append(schema_text[last:start])
        out.append(head + "(" + "\n".join(lines) + ")" +
                   generated_text[g_meta_end:g_end])
        last = end
    out.append(schema_text[last:])
    text = "".join(out)
    for name in sorted(set(generated) - set(overs)):
        start, _, end, _ = generated[name]
        text = text.rstrip("\n") + "\n\n" + generated_text[start:end] + "\n"
    composed, count = SUBLAYER.subn("", text, count=1)
    if not count:
        raise ValueError("schema.usda does not sublayer " + GENERATED)
    return composed


def main():
    if len(sys.argv) != 3:
        sys.stderr.write(__doc__)
        return 2
    schema = sys.argv[1]
    with open(schema, encoding="utf-8") as f:
        schema_text = f.read()
    with open(os.path.join(os.path.dirname(os.path.abspath(schema)),
                           GENERATED), encoding="utf-8") as f:
        generated_text = f.read()
    with open(sys.argv[2], "w", encoding="utf-8", newline="\n") as f:
        f.write(compose(schema_text, generated_text))
    return 0


if __name__ == "__main__":
    sys.exit(main())
