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

    run: NAME                      the lessons after this go into build/NAME.script
                                   (one run of the app per starter shot)
    view: X0 Y0 Z0 X1 Y1 Z1        the shot's bounding box; with the front view
                                   (orbitfront) it places the cube on screen
    range: START END               the shot's frame range, for frame/slidekey
    cube: X Y                      where the cube's centre is now (world units)
    cubeat X Y RZ                  the cube's centre and Z turn on the current
                                   frame, when a later pass comes back to it
    squashat V                     the Squash control's Y scale on the current
                                   frame, so squashto knows where it starts

Cube and timeline commands, worked out from view:, range: and calib.txt:

    orbitfront                     Alt-drag that turns the default camera
                                   (yaw 30, pitch 15) to a straight front view
    clickcube                      clicks the cube control's wire and selects it
    hovercube                      points at the cube control's wire
    scrub A B [N]                  drags along the ruler from frame A to B
    moveto X Y                     drags the move gizmo's centre box so the
                                   cube's centre goes to X, Y (press W first)
    turn D                         drags the rotate gizmo's view ring D degrees,
                                   counterclockwise on screen (press E first)
    frame N                        clicks frame N on the timeline's ruler
    slidekey A B [copy]            middle-drags the key mark at frame A to B
                                   (copy holds Shift, so it copies)
    rangeend N                     drags the playback range's end to frame N
    hoversquash                    points at the Squash arrow above the cube
    clicksquash                    clicks the Squash arrow above the cube and
                                   selects the Squash control
    squashto V                     drags the scale gizmo's Y handle so the
                                   Squash control's Y scale becomes V (press R
                                   first); it pivots at the cube's base

$NAME stands for a point from the calibration file (NAME = x y); a single
number is read the same way (NAME = x).
"""
import math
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

# Layout numbers read from the ovRig source; calib.txt can override any of
# them once they have been measured on the real window.
DEFAULTS = {
    "VIEW_W": 1600.0,      # viewport pixels across (the window's width)
    "VIEW_H": 804.0,       # viewport pixels down: 900 less the 96 px timeline
    "FOV": 35.0,           # OrbitCamera's vertical field of view, degrees
    "ORBIT_RATE": 0.3,     # degrees of yaw or pitch per pixel of Alt-drag
    "TL_X0": 0.0075,       # the ruler's first frame: the 12 px EDGE inset
    "TL_X1": 0.9925,       # the ruler's last frame
    "RULER_Y": 1.0137,     # middle of the 22 px ruler under the viewport
    "LANE_Y": 1.0373,      # middle of the first 16 px key lane
    "RANGE_Y": 1.1095,     # middle of the 16 px range bar at the bottom
    "VIEW_RING": 96.0,     # rotate gizmo's view ring radius, px (1.2 x 80)
    "WIRE": 1.15,          # the cube control's wire box, half-size in units
    "GIZMO": 80.0,         # gizmo handle length, px (Settings::size)
    "ARROW": 2.65,         # the Squash arrow's middle, units above the base
}


def load_calib(path):
    points = {}
    if not path or not os.path.exists(path):
        return points
    for line in open(path, encoding="utf-8"):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        m = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([-\d.]+)(?:\s+([-\d.]+))?$", line)
        if not m:
            sys.exit(f"calib: cannot read '{line}'")
        if m.group(3) is None:
            points[m.group(1)] = float(m.group(2))
        else:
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
        self.runs = {}
        self.run_name = None
        self.use_run("course")
        self.view = None
        self.frames = None
        self.cube = None         # [x, y, rz] of the cube's centre, world units
        self.squash = 1.0        # the Squash control's Y scale now
        self.range_end = None

    def use_run(self, name):
        self.run_name = name
        self.lines = self.runs.setdefault(name, [])

    def num(self, name):
        v = self.points.get(name, DEFAULTS.get(name))
        if v is None:
            self.missing.add(name)
            return 0.0
        return v[0] if isinstance(v, tuple) else v

    # -- the front view and the timeline -----------------------------
    def to_screen(self, x, y):
        """Viewport fractions of a point in the z = 0 plane, seen from the
        front after ovRig framed the shot's box (frame_points_within)."""
        if not self.view:
            raise ValueError("view: is needed before cube commands")
        lo, hi = self.view[:3], self.view[3:]
        c = [(a + b) / 2 for a, b in zip(lo, hi)]
        r = max(0.5, math.dist(lo, hi) / 2)
        half = math.radians(self.num("FOV")) / 2
        dist = r * 1.25 / math.sin(half)
        w, h = self.num("VIEW_W"), self.num("VIEW_H")
        focal = (h / 2) / math.tan(half)
        ppu = focal / (dist - (0 - c[2]))
        px = w / 2 + (x - c[0]) * ppu
        py = h / 2 - (y - c[1]) * ppu
        fx, fy = self.points.get("CUBE_FIX", (0.0, 0.0))
        return px / w + fx, py / h + fy

    def base(self):
        """The Squash control's pivot: the cube's base, one unit below the
        centre in the cube's own frame."""
        cx, cy, rz = self.cube
        a = math.radians(rz)
        return cx + math.sin(a), cy - math.cos(a)

    def pixels(self, dx, dy):
        return dx / self.num("VIEW_W"), dy / self.num("VIEW_H")

    def frame_x(self, n):
        if not self.frames:
            raise ValueError("range: is needed before frame commands")
        start, end = self.frames
        x0, x1 = self.num("TL_X0"), self.num("TL_X1")
        return x0 + (n - start) / max(1.0, end - start) * (x1 - x0)
    # -- helpers ------------------------------------------------------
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
        elif head == "orbitfront":
            # OrbitCamera.orbit: yaw -= dx * rate, pitch += dy * rate.
            rate = self.num("ORBIT_RATE")
            dx, dy = self.pixels(30.0 / rate, -15.0 / rate)
            x, y = self.points.get("ORBIT", (0.25, 0.75))
            self.drag(x, y, x + dx, y + dy, 40, ["alt"])
        elif head == "clickcube":
            # The wire box's right edge at the cube's height, then a select
            # by name so a click that lands on the mesh still picks the control.
            cx, cy = self.cube[0], self.cube[1]
            x, y = self.to_screen(cx + self.num("WIRE") * 0.97, cy)
            self.pointer("press", x, y, [])
            self.pointer("release", x, y, [])
            self.emit("select Cube")
            self.emit("wait 1")
        elif head == "hovercube":
            x, y = self.to_screen(self.cube[0] + self.num("WIRE") * 0.97, self.cube[1])
            self.cursor = [x, y]
            self.emit(f"hover {self.fmt(x, y)}")
        elif head == "scrub":
            a, b = float(words[1]), float(words[2])
            count = int(words[3]) if len(words) > 3 else 40
            y = self.num("RULER_Y")
            self.drag(self.frame_x(a), y, self.frame_x(b), y, count, [])
        elif head == "moveto":
            tx, ty = float(words[1]), float(words[2])
            x1, y1 = self.to_screen(self.cube[0], self.cube[1])
            x2, y2 = self.to_screen(tx, ty)
            steps = max(12, int(math.dist((x1, y1), (x2, y2)) * 120))
            self.drag(x1, y1, x2, y2, steps, [])
            self.cube[0], self.cube[1] = tx, ty
        elif head == "turn":
            deg = float(words[1])
            cx, cy = self.to_screen(self.cube[0], self.cube[1])
            ring = self.num("VIEW_RING")
            def on_ring(a):
                dx, dy = self.pixels(ring * math.cos(math.radians(a)),
                                     -ring * math.sin(math.radians(a)))
                return cx + dx, cy + dy
            start = 60.0
            steps = max(12, int(abs(deg) / 3))
            self.pointer("press", *on_ring(start), [])
            for i in range(1, steps + 1):
                self.pointer("move", *on_ring(start + deg * i / steps), [])
            self.pointer("release", *on_ring(start + deg), [])
            self.emit("wait 1")
            self.cube[2] += deg
        elif head == "frame":
            n = float(words[1])
            x = self.frame_x(n)
            self.set_caption(f"Frame {n:g}")
            self.pointer("press", x, self.num("RULER_Y"), [])
            self.pointer("release", x, self.num("RULER_Y"), [])
            self.emit("wait 1")
        elif head == "slidekey":
            a, b = float(words[1]), float(words[2])
            mods = ["middle"] + (["shift"] if "copy" in words[3:] else [])
            y = self.num("LANE_Y")
            self.drag(self.frame_x(a), y, self.frame_x(b), y, 20, mods)
        elif head == "rangeend":
            n = float(words[1])
            y = self.num("RANGE_Y")
            end = self.range_end if self.range_end is not None else self.frames[1]
            self.drag(self.frame_x(end), y, self.frame_x(n), y, 30, [])
            self.range_end = n
        elif head == "cubeat":
            self.cube = [float(words[1]), float(words[2]), float(words[3])]
        elif head == "squashat":
            self.squash = float(words[1])
        elif head == "clicksquash":
            bx, by = self.base()
            a = math.radians(self.cube[2])
            up = self.num("ARROW") * self.squash
            x, y = self.to_screen(bx - math.sin(a) * up, by + math.cos(a) * up)
            self.pointer("press", x, y, [])
            self.pointer("release", x, y, [])
            self.emit("select Squash")
            self.emit("wait 1")
        elif head == "hoversquash":
            bx, by = self.base()
            a = math.radians(self.cube[2])
            up = self.num("ARROW") * self.squash
            x, y = self.to_screen(bx - math.sin(a) * up, by + math.cos(a) * up)
            self.cursor = [x, y]
            self.emit(f"hover {self.fmt(x, y)}")
        elif head == "squashto":
            # Scale handles: the factor is the cursor's distance from the
            # pivot over its distance when the drag began (gizmo.rs), and
            # the world-oriented Y handle scales the sy avar.
            v = float(words[1])
            px, py = self.to_screen(*self.base())
            reach = 0.75 * self.num("GIZMO")
            factor = v / self.squash
            _, y1 = self.pixels(0, -reach)
            _, y2 = self.pixels(0, -reach * factor)
            self.drag(px, py + y1, px, py + y2, 20, [])
            self.squash = v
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
        header_done = False
        for raw in open(path, encoding="utf-8"):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            m = re.match(r"(title|blender|summary|say|caption|run|view|range|cube):\s*(.*)$", line)
            if m:
                kind, text = m.groups()
                if kind == "run":
                    self.use_run(text.strip())
                    meta["run"] = text.strip()
                elif kind == "view":
                    self.view = [float(v) for v in text.split()]
                elif kind == "range":
                    self.frames = [float(v) for v in text.split()]
                    self.range_end = None
                elif kind == "cube":
                    self.cube = [float(v) for v in text.split()][:2] + [0.0]
                    self.squash = 1.0
                elif kind == "say":
                    cue = {"id": f"{self.seg}_{len(meta['cues']):02d}", "text": text}
                    meta["cues"].append(cue)
                    self.pending_cues.append(cue["id"])
                elif kind == "caption":
                    self.set_caption(text)
                else:
                    meta[kind] = text
                continue
            if not header_done:
                self.lines.append(f"# ---- {self.seg}")
                header_done = True
            try:
                self.run(line)
            except (ValueError, TypeError) as e:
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
    lines = 0
    for name, run in course.runs.items():
        if not run:
            continue
        with open(os.path.join(a.out, f"{name}.script"), "w", encoding="utf-8") as f:
            f.write("# Generated by tools/expand.py; run with --size 1600x900.\n")
            f.write("\n".join(run) + "\n")
        lines += len(run)
        print(f"build/{name}.script: {len(run)} steps")
    with open(os.path.join(a.out, "track.json"), "w", encoding="utf-8") as f:
        json.dump(course.track, f)
    with open(os.path.join(a.out, "narration.json"), "w", encoding="utf-8") as f:
        json.dump(course.lessons, f, indent=1)
    frames = sum(len(v) for v in course.track.values())
    cues = sum(len(l["cues"]) for l in course.lessons)
    print(f"{lines} script lines, {frames} frames, {cues} narration cues")
    for seg in course.track:
        dirs = os.path.join(a.frames, seg)
        print(f"  frames for {seg} go to {dirs} (make it before the run)")
    if course.missing:
        print("calibration points still missing: " + ", ".join(sorted(course.missing)))
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
