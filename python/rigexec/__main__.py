"""``python -m rigexec explain|check rig.usda [/Asset/Rig]``."""

import argparse
import sys

from pxr import Usd

import rigexec


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m rigexec")
    parser.add_argument("command", choices=("explain", "check"))
    parser.add_argument("file")
    parser.add_argument("rig", nargs="?", help="rig root, else every one")
    parser.add_argument("--frames", help="check: first:last")
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--solid", action="append", default=[],
                        help="check: a prim the cloth must not pass through")
    options = parser.parse_args(argv)
    rigexec.load_schema_plugin()
    stage = Usd.Stage.Open(options.file)
    roots = [options.rig] if options.rig else [
        str(p.GetPath()) for p in stage.Traverse()
        if p.GetTypeName() == "RigExecRoot"]
    if not roots:
        parser.error("%s has no RigExecRoot" % options.file)
    for root in roots:
        if options.command == "explain":
            print(rigexec.explain(stage, root))
        else:
            frames = (tuple(int(f) for f in options.frames.split(":"))
                      if options.frames else None)
            print(rigexec.check(stage, root, frames, options.samples,
                                options.solid))
    return 0


if __name__ == "__main__":
    sys.exit(main())
