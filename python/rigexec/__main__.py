"""``python -m rigexec explain|check|try|picture rig.usda [/Asset/Rig]``."""

import argparse
import ast
import sys

from pxr import Usd

import rigexec


def _value(text):
    try:
        return ast.literal_eval(text)
    except (ValueError, SyntaxError):
        return {"true": True, "false": False}.get(text.lower(), text)


def _view(options):
    """The picture arguments that were given."""
    out = {name: getattr(options, name) for name in ("look_at", "size")
           if getattr(options, name)}
    if options.view:
        out["view"] = (options.view if options.view in rigexec.sheet.VIEWS
                       else tuple(map(float, options.view.split(","))))
    if options.guides:
        out["guides"] = True
    return out


def _parser():
    parser = argparse.ArgumentParser(prog="python -m rigexec")
    commands = parser.add_subparsers(dest="command", required=True)

    def command(name, text, plays=True, draws=True):
        sub = commands.add_parser(name, help=text, description=text)
        sub.add_argument("file")
        sub.add_argument("rig", nargs="?", help="rig root, else the only one")
        if plays:
            sub.add_argument("--frames", help="first:last")
            sub.add_argument("--samples", type=int, help=(
                "places to play four frames at, instead of every frame"))
            sub.add_argument("--solid", action="append", default=[], help=(
                "a prim the cloth must not pass through; repeatable"))
            sub.add_argument("--picture", help="PNG to draw from the same play")
        if draws:
            sub.add_argument("--at", help="frames to draw: 1,30,60")
            sub.add_argument("--view", help=(
                "front, back, left, right, top, hero, or turn,tilt"))
            sub.add_argument("--look-at", help=(
                "prim path or cloth piece to follow close up"))
            sub.add_argument("--size", type=int, help="pixels a cell")
            sub.add_argument("--guides", action="store_true")
        return sub

    command("explain", "print the rig as the engine reads it",
            plays=False, draws=False)
    command("check", "play the rig and measure what goes wrong")
    tries = command("try", "play several settings and rank them")
    tries.add_argument("--set", action="append", default=[], required=True,
                       metavar="NAME=A,B,C", help=(
                           "a cloth or contact setting, or an attribute path, "
                           "and values to try; repeat for combinations"))
    tries.add_argument("--keep", metavar="N", help=(
        "write try N, or 'best', into the file"))
    command("picture", "draw some frames into a PNG", plays=False
            ).add_argument("--out", default="rig.png")
    return parser


def main(argv=None):
    parser = _parser()
    options = parser.parse_args(argv)
    rigexec.load_schema_plugin()
    stage = Usd.Stage.Open(options.file)
    roots = [options.rig] if options.rig else [
        str(p.GetPath()) for p in stage.Traverse()
        if p.GetTypeName() == "RigExecRoot"]
    if not roots:
        parser.error("%s has no RigExecRoot" % options.file)
    if len(roots) > 1 and options.command in ("try", "picture"):
        parser.error("say which rig: %s" % ", ".join(roots))
    try:
        return _run(options, stage, roots, parser)
    except ValueError as error:  # a wrong name or value, not a crash
        parser.exit(1, "%s\n" % error)


def _run(options, stage, roots, parser):
    if options.command == "explain":
        for root in roots:
            print(rigexec.explain(stage, root))
        return 0
    at = [int(f) for f in options.at.split(",")] if options.at else None
    if options.command == "picture":
        shown = rigexec.picture(stage, roots[0], options.out, at,
                                **_view(options))
        print("%s, frames %s" % (options.out, ", ".join(map(str, shown))))
        return 0
    play = {"frames": tuple(int(f) for f in options.frames.split(":"))
            if options.frames else None,
            "samples": options.samples, "solid": options.solid}
    if options.picture:
        play.update(_view(options), picture=options.picture, at=at)
    if options.command == "check":
        for root in roots:
            print(rigexec.check(stage, root, **play))
        return 0
    tries = {}
    for one in options.set:
        name, _, values = one.partition("=")
        if not values:
            parser.error("--set needs NAME=VALUE[,VALUE...], not %s" % one)
        tries[name] = [_value(v) for v in values.split(",")]
    found = rigexec.try_settings(
        stage, roots[0], tries, done=lambda one: print(
            "played %d  %s" % (one.number, one.name), file=sys.stderr), **play)
    print(found)
    if options.keep:
        kept = found.keep(None if options.keep == "best"
                          else int(options.keep))
        stage.GetEditTarget().GetLayer().Save()
        print("Kept %d, %s%s" % (
            kept.number, kept.name, "" if kept.number == 0 else
            ", in %s" % options.file))
    return 0


if __name__ == "__main__":
    sys.exit(main())
