"""Pictures of a rig without a viewer: ``picture`` draws a contact sheet.

A small software renderer over numpy: flat-shaded triangles in their display
colours, straight-on (orthographic) cameras, a label over every cell and red
marks where ``check`` found cloth passing through something. It needs no GPU,
window or Hydra, so it works wherever the rig evaluates. It is for looking at
poses, not for final pictures.
"""

import struct
import zlib

from ._mesh import faces, mesh_at, numpy, pieces, prim_at, rest_points, triangles

VIEWS = {  # turn about the up axis from the front, tilt down, in degrees
    "front": (0, 0), "right": (90, 0), "back": (180, 0), "left": (-90, 0),
    "top": (0, 90), "hero": (35, 20)}
_BACK = (238, 240, 243)
_INK = (40, 44, 52)
_MARK = (226, 36, 36)

# 5 x 7 glyphs, a row of 5 bits per hexadecimal pair, top row first.
_GLYPHS = {
    " ": "00000000000000", "0": "0e11131519110e", "1": "040c040404040e",
    "2": "0e11010204081f", "3": "1f02040201110e", "4": "02060a121f0202",
    "5": "1f101e0101110e", "6": "0608101e11110e", "7": "1f010204080808",
    "8": "0e11110e11110e", "9": "0e11110f01020c", "A": "0e1111111f1111",
    "B": "1e11111e11111e", "C": "0e11101010110e", "D": "1c12111111121c",
    "E": "1f10101e10101f", "F": "1f10101e101010", "G": "0e11101711110f",
    "H": "1111111f111111", "I": "0e04040404040e", "J": "0702020202120c",
    "K": "11121418141211", "L": "1010101010101f", "M": "111b1515111111",
    "N": "11111915131111", "O": "0e11111111110e", "P": "1e11111e101010",
    "Q": "0e11111115120d", "R": "1e11111e141211", "S": "0f10100e01011e",
    "T": "1f040404040404", "U": "1111111111110e", "V": "11111111110a04",
    "W": "1111111515150a", "X": "11110a040a1111", "Y": "1111110a040404",
    "Z": "1f01020408101f", ".": "00000000000c0c", ",": "000000000c0408",
    "-": "0000001f000000", "+": "0004041f040400", "=": "00001f001f0000",
    ":": "000c0c000c0c00", "/": "00010204081000", "%": "18190204081303",
    "(": "02040808080402", ")": "08040202020408", "#": "0a0a1f0a1f0a0a",
    "@": "0e11010d15150e", "_": "0000000000001f", "'": "0c040800000000",
    "<": "02040810080402", ">": "08040201020408", "*": "0004150e150400"}


def spread(frames, count=6):
    """``count`` frames over a range, or over a stage's."""
    if hasattr(frames, "GetStartTimeCode"):
        frames = frames.GetStartTimeCode(), frames.GetEndTimeCode()
    first, last = int(frames[0]), int(frames[1])
    count = max(1, min(count, last - first + 1))
    return sorted({first + (last - first) * k // max(1, count - 1)
                   for k in range(count)})


def _write_png(path, image):
    height, width, _ = image.shape
    rows = b"".join(b"\0" + row.tobytes() for row in image)

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data +
                struct.pack(">I", zlib.crc32(kind + data)))

    with open(path, "wb") as out:
        out.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(
            ">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))


def _write(image, text, x, y, scale=2):
    """Draw one line of text, cut off at the picture's edge."""
    np = numpy()
    for letter in text:
        rows = bytes.fromhex(_GLYPHS.get(letter.upper(), _GLYPHS["*"]))
        bits = np.array([[row >> (4 - k) & 1 for k in range(5)]
                         for row in rows], bool)
        bits = bits.repeat(scale, 0).repeat(scale, 1)
        if x + bits.shape[1] > image.shape[1]:
            return
        image[y:y + bits.shape[0], x:x + bits.shape[1]][bits] = _INK
        x += 6 * scale


class Scene:
    """What to draw and from where: the stage's visible meshes, a view, and
    optionally one part or piece to stay close to."""

    def __init__(self, stage, view="hero", look_at=None, size=360,
                 guides=False):
        from pxr import Usd, UsdGeom
        np = numpy()
        self.size = int(size)
        turn, tilt = VIEWS[view] if isinstance(view, str) else view
        self._camera(str(UsdGeom.GetStageUpAxis(stage)), turn, tilt)
        purposes = {"default", "render"} | ({"guide"} if guides else set())
        self.meshes, tris, colors, self.extra, at = [], [], [], [], 0
        first = Usd.TimeCode.EarliestTime()
        shown = [UsdGeom.Mesh(p) for p in stage.Traverse()
                 if p.IsA(UsdGeom.Mesh)]
        for mesh in shown:
            if (mesh.ComputePurpose() not in purposes or
                    mesh.ComputeVisibility(first) == "invisible"):
                continue
            try:
                count, tri = len(rest_points(mesh)), triangles(*faces(mesh))
            except ValueError:
                continue
            color = mesh.GetDisplayColorAttr().Get(first)
            tris.append(tri + at)
            colors.append(np.tile(np.array(
                color[0] if color else (0.6, 0.6, 0.62), float), (len(tri), 1)))
            self.meshes.append(mesh)
            at += count
        if not self.meshes:
            raise ValueError("the stage has no visible mesh to draw")
        self.tris, self.colors = np.concatenate(tris), np.concatenate(colors)
        self.close = self._subject(stage, look_at, shown)

    def _camera(self, up_axis, turn, tilt):
        np = numpy()
        up = np.eye(3)["XYZ".index(up_axis)]
        front = -np.eye(3)[1] if up_axis == "Z" else np.eye(3)[2]
        side = np.cross(up, front)
        turn, tilt = np.radians([turn, tilt])
        level = front * np.cos(turn) + side * np.sin(turn)
        self.toward = level * np.cos(tilt) + up * np.sin(tilt)
        self.right = side * np.cos(turn) - front * np.sin(turn)
        self.up = np.cross(self.toward, self.right)

    def _subject(self, stage, look_at, shown):
        """[(mesh, its points to frame or None for all)] for ``look_at``."""
        from pxr import Usd, UsdGeom

        from ._play import piece_names
        if look_at is None:
            return None
        if not str(look_at).startswith("/"):
            for mesh in shown:
                if not UsdGeom.PrimvarsAPI(mesh).HasPrimvar("pieceNames"):
                    continue
                number, count = pieces(len(rest_points(mesh)), *faces(mesh))
                names = piece_names(mesh, count)
                if look_at in names:
                    return [(mesh, number == names.index(look_at))]
            raise ValueError("no mesh has a piece named %s" % look_at)
        found = [(mesh_at(stage, p, "look_at"), None) for p in Usd.PrimRange(
            prim_at(stage, look_at, "look_at")) if p.IsA(UsdGeom.Mesh)]
        if not found:
            raise ValueError("%s has no mesh to look at" % look_at)
        return found

    def posed(self, read):
        """Points to draw and points to frame, from a ``posed_reader``."""
        np = numpy()
        points = np.concatenate([read(mesh) for mesh in self.meshes])
        close = None if self.close is None else np.concatenate(
            [read(mesh) if pick is None else read(mesh)[pick]
             for mesh, pick in self.close])
        return points, close

    def flat(self, points):
        """(across, up, toward the camera) of world points."""
        np = numpy()
        return points @ np.stack([self.right, self.up, self.toward], 1)

    def span(self, posed):
        """(low corner, high corner) in the picture of what to show."""
        np = numpy()
        points, close = posed
        flat = self.flat(points[np.unique(self.tris)] if close is None
                         else close)[:, :2]
        return flat.min(0), flat.max(0)

    def draw(self, points, middle, half, marks=()):
        """One square picture, (size, size, 3) uint8."""
        np = numpy()
        wide = 2 * self.size  # drawn at twice the size, then averaged
        corners = self.flat(points)[self.tris]
        normal = np.cross(corners[:, 1] - corners[:, 0],
                          corners[:, 2] - corners[:, 0])
        length = np.linalg.norm(normal, axis=1)
        facing = np.abs(normal @ (0.35, 0.45, 0.82)) / np.where(
            length > 0, length, 1)
        shade = np.clip(self.colors * (0.3 + 0.8 * facing)[:, None], 0, 1)
        # Display colours are linear; the picture is not.
        shade = np.vstack([np.array(_BACK, float),
                           255 * shade ** (1 / 2.2)])
        scale = wide / (2 * half)
        x = (corners[..., 0] - middle[0] + half) * scale
        y = (middle[1] + half - corners[..., 1]) * scale
        hit = _nearest_triangle(x, y, corners[..., 2], wide)
        image = shade[hit.reshape(wide, wide) + 1]
        image = image.reshape(self.size, 2, self.size, 2, 3).mean((1, 3))
        image = image.astype(np.uint8)
        if len(marks):
            flat = self.flat(np.asarray(marks))[:, :2]
            px = ((flat[:, 0] - middle[0] + half) * scale / 2).astype(int)
            py = ((middle[1] + half - flat[:, 1]) * scale / 2).astype(int)
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    a, b = px + dx, py + dy
                    ok = (a >= 0) & (b >= 0) & (a < self.size) & (
                        b < self.size)
                    image[b[ok], a[ok]] = _MARK
        return image


def _nearest_triangle(x, y, depth, wide):
    """The number of the triangle seen at every pixel centre, -1 for none."""
    np = numpy()
    x, y = x.astype(np.float32), y.astype(np.float32)
    x0 = np.clip(np.ceil(x.min(1) - 0.5), 0, wide).astype(int)
    x1 = np.clip(np.floor(x.max(1) - 0.5), -1, wide - 1).astype(int)
    y0 = np.clip(np.ceil(y.min(1) - 0.5), 0, wide).astype(int)
    y1 = np.clip(np.floor(y.max(1) - 0.5), -1, wide - 1).astype(int)
    area = ((x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0]) -
            (x[:, 2] - x[:, 0]) * (y[:, 1] - y[:, 0]))
    across, count = x1 - x0 + 1, (x1 - x0 + 1) * (y1 - y0 + 1)
    use = np.flatnonzero((x1 >= x0) & (y1 >= y0) & (np.abs(area) > 1e-9))
    lo, hi = depth.min(), depth.max()
    near = (hi - depth) / max(hi - lo, 1e-12)  # 0 is nearest
    # Depth above, triangle number below, so that the least value wins.
    seen = np.full(wide * wide, np.iinfo(np.uint64).max, np.uint64)
    ends = np.cumsum(count[use])
    at = 0
    while at < len(use):
        stop = max(at + 1, int(np.searchsorted(
            ends, (ends[at - 1] if at else 0) + (1 << 21), "right")))
        part = use[at:stop]
        at = stop
        tri = np.repeat(part, count[part])
        start = np.repeat(np.cumsum(count[part]) - count[part], count[part])
        step = np.arange(len(tri)) - start
        px = x0[tri] + step % across[tri]
        py = y0[tri] + step // across[tri]
        cx, cy = (px + 0.5).astype(np.float32), (py + 0.5).astype(np.float32)
        weights = []
        for a, b in ((1, 2), (2, 0), (0, 1)):
            weights.append(((x[tri, a] - cx) * (y[tri, b] - cy) -
                            (x[tri, b] - cx) * (y[tri, a] - cy)) / area[tri])
        inside = np.minimum.reduce(weights) >= -1e-6
        tri = tri[inside]
        z = sum(w[inside] * near[tri, k] for k, w in enumerate(weights))
        code = (np.clip(z, 0, 1) * (2 ** 31)).astype(np.uint64) << np.uint64(32)
        np.minimum.at(seen, py[inside] * wide + px[inside],
                      code | tri.astype(np.uint64))
    return np.where(seen == np.iinfo(np.uint64).max, -1,
                    (seen & np.uint64(0xffffffff)).astype(np.int64))


class Shots:
    """A scene at the frames a ``Play`` kept for it."""

    def __init__(self, scene, play, report=None):
        self.scene, self.frames, self.posed = scene, play.shots, play.scene_at
        self.marks = [data["marks"] for data in
                      report["cloth"].values()] if report else []


def draw_sheet(rows, path):
    """Write a PNG with a row for every ``(label, Shots)``, all seen from one
    place: the whole model at every frame, or the subject wherever it is."""
    np = numpy()
    cells = [(label if k == 0 else "", shots, frame)
             for label, shots in rows for k, frame in enumerate(shots.frames)]
    spans = [shots.scene.span(shots.posed[frame]) for _, shots, frame in cells]
    follow = cells[0][1].scene.close is not None
    if not follow:
        spans = [(np.min([lo for lo, _ in spans], 0),
                  np.max([hi for _, hi in spans], 0))] * len(spans)
    half = max(float((hi - lo).max()) for lo, hi in spans) * (
        0.65 if follow else 0.52) or 1.0
    images = []
    for (label, shots, frame), (lo, hi) in zip(cells, spans):
        marks = [m[frame] for m in shots.marks if frame in m]
        image = shots.scene.draw(shots.posed[frame][0], (lo + hi) / 2, half,
                                 np.concatenate(marks) if marks else ())
        _write(image, str(frame), 6, 6)
        _write(image, label, 6, 26)
        images.append(image)
    across = len(rows[0][1].frames)
    if len(rows) == 1:
        across = min(3, across)
    while len(images) % across:
        images.append(np.full_like(images[0], _BACK))
    _write_png(path, np.concatenate([
        np.concatenate(images[k:k + across], 1)
        for k in range(0, len(images), across)]))


def picture(stage, rig_path="/Rig", path="rig.png", frames=None, view="hero",
            look_at=None, size=360, guides=False):
    """Draw the rig at some frames into one PNG, and return the frames.

    Needs no viewer or GPU. ``frames`` is a list, six over the stage's range
    unless given; each cell of the sheet has its frame number. ``view`` is
    front, back, left, right, top, hero, or (turn, tilt) in degrees from the
    front. ``look_at`` is a prim path, or the name of a cloth piece
    (``name_pieces``), to follow close up. ``size`` is a cell's width in
    pixels. ``guides`` also draws guide meshes: collider shells, strips.

    ``rigexec.check(..., picture=path)`` draws the same sheet from the frames
    it plays anyway, and marks where cloth passes through things."""
    from . import load_schema_plugin
    from ._play import Play
    load_schema_plugin()
    scene = Scene(stage, view, look_at, size, guides)
    shots = sorted({int(f) for f in (frames or spread(stage))})
    play = Play(stage, rig_path, (shots[0], shots[-1]), scene=scene,
                shots=shots, only_shots=True)
    draw_sheet([("", Shots(scene, play))], path)
    return play.shots


__all__ = ["picture"]
