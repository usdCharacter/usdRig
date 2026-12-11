#!/usr/bin/env python3
"""Turns the lesson storyboards into one ovRig --script run that saves a frame
after every recorded step, plus the cursor/caption track and narration cues
that assemble.py needs.

    python3 tools/expand.py --calib calib.txt --frames D:/ovrig_frames \
        --out build storyboards/*.story

Writes build/course.script, build/track.json and build/narration.json.

Storyboard lines are ovRig script commands (see ovrig/crates/ovrig-app/src/
script.rs) plus these directives:

    title: / blender: / summary:   lesson metadata for the page
    say: TEXT                      a narration cue at the next recorded frame
    caption: TEXT                  an on-screen caption for about two seconds
    rec on | rec off               save frames from here, or stop
    hold N                         N recorded frames with no input
    dragby P DX DY [N] [mods]      a drag from point P by DX, DY (fractions)
    step N                         N frames forward with the right arrow, no caption
    play N                         shows "Space" and steps N frames: playback
                                   runs on the wall clock, which saving every
                                   frame would make uneven, so it is stepped

$NAME stands for a point from the calibration file (NAME = x y).
"""
import argparse
import json
import os
import re
import sys

FPS_NOTE = "frames are shown at 30 per second by assemble.py"
CAPTION_FRAMES = 45
KEY_LABELS = {
    "space": "Space", "home": "Home", "end": "End", "right": "Right arrow",
    "left": "Left arrow", ",": ", (previous key)", ".": ". (next key)",
    "escape": "Esc", "delete": "Delete", "ctrl+z": "Ctrl+Z",
    "ctrl+shift+z": "Ctrl+Shift+Z", "s": "S (set key)", "w": "W (move)",
    "e": "E (rotate)", "r": "R (scale)", "f": "F (frame)", "g": "G (graph editor)",
    "a": "A (frame all)", "t": "T (next tangent type)", "b": "B (break / unify)",
    "i": "I (insert key)",
}
MODS = {"shift", "ctrl", "alt", "middle"}


def load_calib(path):
    points = {}
    if not path or not os.path.exists(path):
        return points
    for line in open(path, encoding="utf-8"):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        m = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([-\d.]+)\s+([-\d.]+)$", line)
        if not m:
            sys.exit(f"calib: cannot read '{line}'")
        points[m.group(1)] = (float(m.group(2)), float(m.group(3)))
    return points


class Course:
    def __init__(self, frames_dir, points):
        self.frames_dir = frames_dir.rstrip("/\\")
        self.points = points
        self.lines = []          # the ovRig script
        self.track = {}          # segment -> list of frame records
        self.lessons = []        # metadata and cues, in order
        self.missing = set()
        self.seg = None
        self.rec = False
        self.cursor = None
        self.down = False
        self.mods = []
        self.caption = None
        self.caption_left = 0
        self.pending_cues = []

    # -- helpers -------------------------------------------------------
    def point(self, word):
        if word.startswith("$"):
            name = word[1:]
            if name not in self.points:
                self.missing.add(name)
                return (0.5, 0.5)
            return self.points[name]
        return None

    def numbers(self, words, count):
        """Reads `count` numbers, letting a $POINT stand for two."""
        out, rest = [], list(words)
        while len(out) < count:
            if not rest:
                raise ValueError("not enough numbers")
            w = rest.pop(0)
            p = self.point(w)
            if p is not None:
                out.extend(p)
            else:
                out.append(float(w))
        return out[:count], rest

    def emit(self, line, recorded=True):
        """One step of the app, then a saved frame when recording."""
        self.lines.append(line)
        if not (self.rec and recorded):
            if self.caption_left > 0:
                self.caption_left -= 1
            return
        frames = self.track[self.seg]
        name = f"{self.frames_dir}/{self.seg}/f{len(frames):05d}.ppm"
        self.lines.append(f"save {name}")
        record = {
            "file": f"{self.seg}/f{len(frames):05d}.ppm",
            "cursor": self.cursor,
            "down": self.down,
            "mods": list(self.mods),
            "caption": self.caption if self.caption_left > 0 else None,
        }
        if self.pending_cues:
            record["cues"] = self.pending_cues
            self.pending_cues = []
        frames.append(record)
        if self.caption_left > 0:
            self.caption_left -= 1

    def set_caption(self, text):
        self.caption, self.caption_left = text, CAPTION_FRAMES

    @staticmethod
    def fmt(x, y):
        return f"{x:.4f} {y:.4f}"

    # -- commands ------------------------------------------------------
    def pointer(self, phase, x, y, mods):
        self.cursor = [x, y]
        self.mods = mods
        if phase == "press":
            self.down = True
        word = " ".join(mods)
        self.emit(f"{phase} {self.fmt(x, y)} {word}".rstrip())
        if phase == "release":
            self.down = False

    def drag(self, x1, y1, x2, y2, count, mods):
        self.pointer("press", x1, y1, mods)
        for i in range(1, count + 1):
            t = i / count
            self.pointer("move", x1 + (x2 - x1) * t, y1 + (y2 - y1) * t, mods)
        self.pointer("release", x2, y2, mods)
        self.emit("wait 1")

    def run(self, line):
        words = line.split()
        head = words[0]
        if head in ("wait", "hold"):
            n = int(words[1])
            for _ in range(n):
                self.emit("wait 1", recorded=(head == "hold" or self.rec))
        elif head == "rec":
            self.rec = words[1] == "on"
            self.caption_left = 0
        elif head == "click":
            (x, y), rest = self.numbers(words[1:], 2)
            mods = [w for w in rest if w in MODS]
            self.pointer("press", x, y, mods)
            self.pointer("release", x, y, mods)
            self.emit("wait 1")
        elif head in ("press", "move", "release"):
            (x, y), rest = self.numbers(words[1:], 2)
            self.pointer(head, x, y, [w for w in rest if w in MODS])
        elif head == "hover":
            (x, y), _ = self.numbers(words[1:], 2)
            self.cursor = [x, y]
            self.emit(f"hover {self.fmt(x, y)}")
        elif head in ("drag", "dragby"):
            if head == "drag":
                (x1, y1, x2, y2), rest = self.numbers(words[1:], 4)
            else:
                (x1, y1, dx, dy), rest = self.numbers(words[1:], 4)
                x2, y2 = x1 + dx, y1 + dy
            count = 12
            if rest and rest[0].isdigit():
                count = int(rest.pop(0))
            self.drag(x1, y1, x2, y2, count, [w for w in rest if w in MODS])
        elif head == "menu":
            nums, _ = self.numbers(words[1:], 2 if len(words) <= 3 else 4)
            self.cursor = nums[-2:]
            self.set_caption("Right-click: marking menu")
            self.emit("menu " + " ".join(f"{n:.4f}" for n in nums))
        elif head == "scroll":
            (x, y, n), _ = self.numbers(words[1:], 3)
            self.cursor = [x, y]
            self.emit(f"scroll {self.fmt(x, y)} {n:g}")
        elif head == "key":
            chord = words[1]
            quiet = len(words) > 2 and words[2] == "quiet"
            if not quiet:
                self.set_caption(KEY_LABELS.get(chord, chord.upper()))
            self.emit(f"key {chord}")
            self.emit("wait 1")
        elif head == "step":
            for _ in range(int(words[1])):
                self.emit("key right")
        elif head == "play":
            self.set_caption("Space (play)")
            for _ in range(int(words[1])):
                self.emit("key right")
            self.set_caption("Space (stop)")
            self.emit("wait 1")
        elif head in ("command", "select", "workspace", "type", "report", "probe", "value", "expect", "keep", "resize"):
            self.emit(line)
        else:
            raise ValueError(f"unknown storyboard command '{head}'")

    def lesson(self, path):
        self.seg = os.path.splitext(os.path.basename(path))[0]
        self.track[self.seg] = []
        self.rec = False
        self.cursor = None
        meta = {"id": self.seg, "cues": []}
        self.lines.append(f"# ---- {self.seg}")
        for raw in open(path, encoding="utf-8"):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            m = re.match(r"(title|blender|summary|say|caption):\s*(.*)$", line)
            if m:
                kind, text = m.groups()
                if kind == "say":
                    cue = {"id": f"{self.seg}_{len(meta['cues']):02d}", "text": text}
                    meta["cues"].append(cue)
                    self.pending_cues.append(cue["id"])
                elif kind == "caption":
                    self.set_caption(text)
                else:
                    meta[kind] = text
                continue
            try:
                self.run(line)
            except ValueError as e:
                sys.exit(f"{path}: {line}: {e}")
        if self.pending_cues:
            self.emit("wait 1")
        self.lessons.append(meta)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", default="calib.txt")
    ap.add_argument("--frames", required=True, help="where the app saves frames")
    ap.add_argument("--out", default="build")
    ap.add_argument("stories", nargs="+")
    a = ap.parse_args()
    course = Course(a.frames, load_calib(a.calib))
    for path in sorted(a.stories):
        course.lesson(path)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "course.script"), "w", encoding="utf-8") as f:
        f.write("# Generated by tools/expand.py; run with --size 1600x900.\n")
        f.write("\n".join(course.lines) + "\n")
    with open(os.path.join(a.out, "track.json"), "w", encoding="utf-8") as f:
        json.dump(course.track, f)
    with open(os.path.join(a.out, "narration.json"), "w", encoding="utf-8") as f:
        json.dump(course.lessons, f, indent=1)
    frames = sum(len(v) for v in course.track.values())
    cues = sum(len(l["cues"]) for l in course.lessons)
    print(f"{len(course.lines)} script lines, {frames} frames, {cues} narration cues")
    for seg in course.track:
        dirs = os.path.join(a.frames, seg)
        print(f"  frames for {seg} go to {dirs} (make it before the run)")
    if course.missing:
        print("calibration points still missing: " + ", ".join(sorted(course.missing)))
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
