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
    cube: X Y                      where the cube's pivot, the middle of its
                                   base, is now (world units); upright, scale 1
    cubeat X Y RZ [RY W H]         the cube's pivot, Z turn, Y turn, width
                                   (sx = sz) and height (sy) on the current
                                   frame, when a later pass comes back to it

Cube and timeline commands, worked out from view:, range: and calib.txt:

    orbitfront                     Alt-drag that turns the default camera
                                   (yaw 30, pitch 15) to a straight front view
    clickcube                      clicks the cube control's wire and selects it
    hovercube                      points at the cube control's wire
    scrub A B [N]                  drags along the ruler from frame A to B
    moveto X Y                     drags the move gizmo's centre box so the
                                   cube's pivot goes to X, Y (press W first)
    turn D                         drags the rotate gizmo's view ring D degrees,
                                   counterclockwise on screen (press E first)
    spin D                         drags across the rotate gizmo's ball, clear of
                                   its rings, so the trackball turns the cube D
                                   degrees about the vertical (press E first)
    scaleto W H                    drags the scale gizmo's centre box, then its
                                   Y handle, so the cube's width becomes W and
                                   its height H (press R first); key l, the
                                   gizmo's orientation, is tracked, so the Y
                                   handle is found along the cube's own up in
                                   Object orientation
    frame N                        clicks frame N on the timeline's ruler
    slidekey A B [copy]            middle-drags the key mark at frame A to B
                                   (copy holds Shift, so it copies)
    rangeend N                     drags the playback range's end to frame N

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
    "i": "I (insert key)", "l": "L (gizmo orientation)",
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
    "GIZMO": 80.0,         # gizmo handle length and ball radius, px
    "CENTRE_BOX": 10.0,    # the gizmo's centre box, half-size in px
    "TOLERANCE": 8.0,      # how near a handle or ring a press must be, px
}
ORIENTATIONS = ["World", "Object", "Parent"]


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
        self.cube = None         # the cube's pose: see set_cube
        self.orient = {}         # gizmo orientation per run of the app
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

    def set_cube(self, x, y, rz=0.0, ry=0.0, w=1.0, h=1.0):
        """The cube's pivot (the middle of its base), its Z and Y turns in
        degrees, its width (sx = sz) and its height (sy)."""
        self.cube = {"x": x, "y": y, "rz": rz, "ry": ry, "w": w, "h": h}

    def up(self):
        """The cube's own up in the front view, world units, y up."""
        a = math.radians(self.cube["rz"])
        return -math.sin(a), math.cos(a)

    def centre(self):
        """The middle of the body: one unit times the height up from the
        pivot, along the cube's own up."""
        ux, uy = self.up()
        h = self.cube["h"]
        return self.cube["x"] + ux * h, self.cube["y"] + uy * h

    def wire_point(self):
        """A point on the wire box's right side, level with its middle."""
        c = self.cube
        cx, cy = self.centre()
        b = math.radians(c["ry"])
        half = self.num("WIRE") * c["w"] * (abs(math.cos(b)) + abs(math.sin(b))) * 0.97
        a = math.radians(c["rz"])
        return cx + half * math.cos(a), cy + half * math.sin(a)

    def pivot_screen(self):
        return self.to_screen(self.cube["x"], self.cube["y"])

    def orientation(self):
        return self.orient.get(self.run_name, "World")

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

    # -- the gizmo's handles -------------------------------------------
    def rings(self):
        """The rotate gizmo's axis rings in the front view, as ellipses
        about the pivot: (half-width, half-height) in px. A ring seen edge
        on is a line, half-width or half-height 0."""
        size = self.num("GIZMO")
        b = math.radians(self.cube["ry"]) if self.orientation() != "World" else 0.0
        return [(size * abs(math.sin(b)), size),   # X ring
                (size, 0.0),                       # Y ring, edge on
                (size * abs(math.cos(b)), size)]   # Z ring

    @staticmethod
    def ellipse_distance(p, a, b):
        best = float("inf")
        for i in range(720):
            t = math.radians(i / 2)
            best = min(best, math.dist(p, (a * math.cos(t), b * math.sin(t))))
        return best

    def spin_start(self):
        """A press point in px from the pivot, inside the ball and well
        clear of every ring and of the view ring."""
        tol = self.num("TOLERANCE")
        size = self.num("GIZMO")
        best, where = -1.0, None
        for dx in range(-50, 51, 5):
            for dy in range(-60, -14, 5):
                p = (dx, dy)
                if math.hypot(*p) > size * 0.8:
                    continue
                clear = min(self.ellipse_distance(p, a, b) for a, b in self.rings())
                if clear > best:
                    best, where = clear, p
        if best < tol * 2:
            raise ValueError("no clear place on the trackball")
        return where

    def handle_dir(self):
        """The scale gizmo's Y handle on screen, px per px, y down."""
        if self.orientation() == "World":
            return 0.0, -1.0
        ux, uy = self.up()
        return ux, -uy

    def scale_to(self, w, h):
        """The centre box scales all three channels by one factor, the
        cursor's distance from the pivot over its distance at the press;
        the Y handle then scales sy alone (gizmo.rs)."""
        px, py = self.pivot_screen()
        c = self.cube
        f = w / c["w"]
        if abs(f - 1) > 0.005:
            off = self.num("CENTRE_BOX") * 0.8
            dx1, dy1 = self.pixels(off, -off)
            dx2, dy2 = self.pixels(off * f, -off * f)
            self.drag(px + dx1, py + dy1, px + dx2, py + dy2, 12, [])
            c["w"], c["h"] = c["w"] * f, c["h"] * f
        g = h / c["h"]
        if abs(g - 1) > 0.005:
            hx, hy = self.handle_dir()
            reach = 0.75 * self.num("GIZMO")
            dx1, dy1 = self.pixels(hx * reach, hy * reach)
            dx2, dy2 = self.pixels(hx * reach * g, hy * reach * g)
            self.drag(px + dx1, py + dy1, px + dx2, py + dy2, 16, [])
            c["h"] = h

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
            if chord == "l":
                now = ORIENTATIONS.index(self.orientation())
                self.orient[self.run_name] = ORIENTATIONS[(now + 1) % 3]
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
            x, y = self.to_screen(*self.wire_point())
            self.pointer("press", x, y, [])
            self.pointer("release", x, y, [])
            self.emit("select Cube")
            self.emit("wait 1")
        elif head == "hovercube":
            x, y = self.to_screen(*self.wire_point())
            self.cursor = [x, y]
            self.emit(f"hover {self.fmt(x, y)}")
        elif head == "scrub":
            a, b = float(words[1]), float(words[2])
            count = int(words[3]) if len(words) > 3 else 40
            y = self.num("RULER_Y")
            self.drag(self.frame_x(a), y, self.frame_x(b), y, count, [])
        elif head == "moveto":
            tx, ty = float(words[1]), float(words[2])
            x1, y1 = self.pivot_screen()
            x2, y2 = self.to_screen(tx, ty)
            steps = max(12, int(math.dist((x1, y1), (x2, y2)) * 120))
            self.drag(x1, y1, x2, y2, steps, [])
            self.cube["x"], self.cube["y"] = tx, ty
        elif head == "turn":
            deg = float(words[1])
            cx, cy = self.pivot_screen()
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
            self.cube["rz"] += deg
        elif head == "spin":
            # A press inside the ball and clear of every ring is the free
            # trackball; a sideways drag turns about the screen's vertical,
            # travel / (2 x radius) x 180 degrees (gizmo.rs).
            deg = float(words[1])
            px, py = self.pivot_screen()
            sx, sy = self.spin_start()
            travel = deg / 180.0 * 2.0 * self.num("GIZMO")
            dx, dy = self.pixels(sx, sy)
            ex, _ = self.pixels(sx + travel, sy)
            steps = max(12, int(abs(travel) / 3))
            self.drag(px + dx, py + dy, px + ex, py + dy, steps, [])
            self.cube["ry"] += deg
        elif head == "scaleto":
            self.scale_to(float(words[1]), float(words[2]))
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
            self.set_cube(*[float(w) for w in words[1:7]])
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
                    x, y = [float(v) for v in text.split()][:2]
                    self.set_cube(x, y)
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
