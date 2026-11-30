#!/usr/bin/env python3
"""Writes the single-layer schema usdGenSchema reads: schema.usda with its
generatedOps.usda sublayer folded in. usdGenSchema generates only the classes
of the layer it is given, so the generated classes, which carry their own
customData, are appended to schema.usda's. Run by bin/gen_schema.sh and
bin/gen_schema.bat; pxr is not imported.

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
    """name -> (start, end) for each spec."""
    out = {}
    for m in pattern.finditer(text):
        i = m.end()
        if text[i] == "(":
            i = _closing(text, i)
        end = _closing(text, text.index("{", i))
        if m.group(1) in out:
            raise ValueError("%s is defined twice" % m.group(1))
        out[m.group(1)] = (m.start(), end)
    return out


def compose(schema_text, generated_text):
    generated = blocks(generated_text, CLASS)
    both = sorted(set(generated) & set(blocks(schema_text, CLASS)))
    if both:
        raise ValueError("schema.usda defines generated class %s" % both[0])
    both = sorted(set(generated) & set(blocks(schema_text, OVER)))
    if both:
        raise ValueError("schema.usda keeps an over of generated class %s; "
                         "its op's schema info carries the customData" %
                         both[0])
    text = schema_text
    for name in sorted(generated):
        start, end = generated[name]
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
