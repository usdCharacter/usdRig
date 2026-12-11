#!/usr/bin/env python3
"""Writes the tutorial page, OUT/index.html, from the storyboards' narration
and, once assemble.py has run, the lesson videos beside it.

    python tools/make_page.py --build build --out site

Without OUT/lessons.json the page shows the lessons with their narration and
a note where each video will go, so it can be published as a draft.
"""
import argparse
import html
import json
import os

MAP = [
    ("The red cube with eyes", "The cube rig in the starter shot", "Its one control, Cube, has Blender's nine channels: location, rotation and scale on X, Y and Z. The eyes ride along."),
    ("The cube's origin at its base", "The Cube control's pivot is at the middle of its base", "It turns about its feet and scales from the floor."),
    ("Squash and stretch: S Z, then S Shift+Z", "R, then drag the Y handle; drag the centre box for the other two axes", "The centre box scales all three axes at once, so set the width with it first, then the height."),
    ("Alt+S: clear scale", "R, then drag the centre box and the Y handle back to 1", "No clear-scale key yet; the drag's readout shows the factor."),
    ("Transform orientation: Local", "L until the gizmo says Object", "A tilted cube then stretches along its own up."),
    ("Click the cube to select it", "Click the cube's wire box", "You select the rig's control, which carries the mesh."),
    ("I: Location, Rotation and Scale", "S: set a key on all nine channels", "No auto keying yet: press S after each pose."),
    ("G: move", "W, then drag the gizmo's centre square or an arrow", "Q goes back to plain selecting."),
    ("R: rotate", "E, then drag a ring", "The outer ring turns the cube in the view's plane. Drag inside the ball, away from the rings, to tumble it, like R R."),
    ("S: scale", "R, then drag a handle", "S is taken by setting keys."),
    ("Numpad side and front views", "Alt-drag to orbit; F frames the shot", "No preset views yet."),
    ("Drag in the timeline to scrub", "Drag along the timeline's top row", ""),
    ("Space: play and stop", "Space", ""),
    ("Jump to keyframe buttons", "Comma and full stop", ""),
    ("Jump to start and end buttons", "Home and End", ""),
    ("End frame field", "Drag the range bar's right handle", "Within the shot's own frame range."),
    ("G on a key: change its timing", "Middle-drag its mark in the key lane", "Shift-drag first to move a whole span."),
    ("Shift+D: duplicate a key to pause", "Shift + middle-drag the key", "It copies the key to where you drop it."),
    ("Move and key again to replace a key", "The same: move the cube and press S", ""),
    ("X: delete a key", "Delete in the graph editor", "The timeline has no delete yet."),
    ("Graph Editor", "G opens it over the viewport; A frames all", "It can also dock on the timeline."),
    ("Drag handles for a hard stop", "T to Linear on the key, or drag its handle", "B breaks a handle so its sides move on their own."),
    ("T: Constant, Linear, Bezier", "T steps auto, spline, linear, flat, step", "Step is Constant; auto and spline are Bezier. T works on the keys you pick in the graph editor, one at a time."),
    ("Ctrl+Z, Ctrl+Shift+Z", "Ctrl+Z, Ctrl+Shift+Z", ""),
]
MISSING = [
    ("Auto Keying", "Not in ovRig yet. Set each key with S."),
    ("Selecting every key to set Constant for blocking", "The graph editor has no select-all for keys yet, so the exercise keeps its blocking keys smooth."),
    ("Keying one channel, such as Rotation only", "S always keys all nine channels. The graph editor's I key adds a key to one curve."),
    ("Typing values in the Transform panel", "No panel for typing a control's values yet. Move it with the gizmo."),
    ("Animating a material", "ovRig has no material editor, so the course skips that part of the video."),
    ("Adding objects, Bevel and smooth shading", "ovRig doesn't build scenes. The cube comes already bevelled, and the floor and wall come ready-made in the starter shots."),
    ("Animating the camera", "ovRig's viewport camera isn't a scene camera you can key, so the exercise has no camera move."),
    ("Render Animation and the Video Sequencer", "Not in ovRig yet. Playblast is planned for a later milestone; this course's videos were captured with ovRig's own script runner."),
]
KEYS = [("S", "Set a key"), ("W / E / R", "Move, rotate, scale"), ("Space", "Play and stop"),
        ("Left / Right", "Step a frame"), ("Home / End", "First and last frame"),
        (", / .", "Previous and next key"), ("G", "Graph editor"), ("A", "Frame every curve"),
        ("T", "Next tangent type"), ("B", "Break or unify"), ("I", "Insert key on a curve"),
        ("L", "Gizmo orientation"), ("F", "Frame the shot"), ("Alt + drag", "Orbit, pan, zoom"), ("Ctrl+Z", "Undo")]


def esc(s):
    return html.escape(s, quote=True)


def lesson_html(lesson, video):
    cues = "".join(f"<li>{esc(c['text'])}</li>" for c in lesson["cues"])
    if video:
        media = (f'<video controls preload="metadata" playsinline poster="{esc(video["poster"])}" '
                 f'src="{esc(video["video"])}"></video>'
                 f'<p class="len">{video["seconds"]:.0f} seconds, narrated</p>')
    else:
        media = ('<div class="todo"><b>Video to come.</b> It is recorded from the real app '
                 'on the RTX PC and narrated there, from the script on the right.</div>')
    return f"""
<section class="lesson" id="{esc(lesson['id'])}">
  <h2>{esc(lesson.get('title', lesson['id']))}</h2>
  <p class="sum">{esc(lesson.get('summary', ''))}</p>
  <div class="two">
    <div class="media">{media}<p class="blender"><b>In Blender:</b> {esc(lesson.get('blender', ''))}</p></div>
    <div><h3>Narration</h3><ol class="say">{cues}</ol></div>
  </div>
</section>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--build", default="build")
    ap.add_argument("--out", default="site")
    a = ap.parse_args()
    lessons = json.load(open(os.path.join(a.build, "narration.json"), encoding="utf-8"))
    videos = {}
    vpath = os.path.join(a.out, "lessons.json")
    if os.path.exists(vpath):
        videos = {v["id"]: v for v in json.load(open(vpath, encoding="utf-8"))}
    draft = len(videos) < len(lessons)
    nav = "".join(f'<a href="#{esc(l["id"])}">{esc(l.get("title", l["id"]).split(":")[0])}</a>' for l in lessons)
    rows = "".join(f"<tr><td>{esc(b)}</td><td>{esc(o)}</td><td>{esc(n)}</td></tr>" for b, o, n in MAP)
    missing = "".join(f"<li><b>{esc(b)}.</b> {esc(n)}</li>" for b, n in MISSING)
    keys = "".join(f"<div><kbd>{esc(k)}</kbd><span>{esc(v)}</span></div>" for k, v in KEYS)
    body = "".join(lesson_html(l, videos.get(l["id"])) for l in lessons)
    total = sum(v["seconds"] for v in videos.values())
    length = f"{round(total / 60)} minutes of narrated video" if videos else "four short narrated lessons"
    note = ('<p class="note">Draft: the written course is complete; the lesson videos are recorded next, '
            'on the RTX PC that runs ovRig.</p>' if draft else "")
    page = f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Animate in ovRig: a beginner's course</title>
<meta name="claude:search" content="A beginner's animation course for ovRig, a standalone USD animation and rigging app, modelled on a well-known Blender course for complete beginners. Narrated lessons cover keyframes, the timeline and the graph editor, with a Blender to ovRig shortcut map and a list of what ovRig does not do yet.">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@500;600&family=Inter:wght@400;600&display=swap" rel="stylesheet">
<style>
:root{{color-scheme:light dark;--bg:light-dark(#dff1f7,#06222e);--ink:light-dark(#06222e,#dff1f7);--soft:light-dark(#4b6570,#9fbac4);--card:light-dark(#ffffff,#0c3242);--line:light-dark(#b9d8e3,#174a5e);--hot:#ff2e7e}}
:root[data-theme=light]{{color-scheme:light}}:root[data-theme=dark]{{color-scheme:dark}}
*{{box-sizing:border-box;min-width:0}}
body{{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,system-ui,sans-serif;overflow-x:clip}}
h1,h2,h3{{font-family:"Space Grotesk",Inter,sans-serif;font-weight:600;line-height:1.08;margin:0 0 .4em}}
h1{{font-size:clamp(34px,5vw,52px)}}h2{{font-size:clamp(26px,3.4vw,36px)}}h3{{font-size:18px}}
main,header>div,footer{{max-width:1240px;margin:0 auto;padding:0 20px}}
header{{background:var(--ink);color:var(--bg);padding:44px 0 36px}}
header p{{font-size:18px;max-width:62ch;margin:.4em 0}}header .note{{color:var(--hot);font-size:15px}}
.hero{{display:grid;grid-template-columns:minmax(0,1.1fr) minmax(0,1fr);gap:28px;align-items:center}}
@media(max-width:820px){{.hero,.two{{grid-template-columns:minmax(0,1fr)!important}}}}
svg.tl{{width:100%;height:auto;display:block}}
nav{{position:sticky;top:0;z-index:2;background:var(--bg);border-bottom:1px solid var(--line)}}
nav .scroll{{display:flex;gap:6px;max-width:1240px;margin:0 auto;padding:8px 16px;overflow-x:auto}}
nav a{{flex:none;color:var(--ink);text-decoration:none;padding:10px 12px;border-radius:8px;font-weight:600;font-size:15px}}
nav a:hover,nav a:focus-visible{{background:var(--card);outline:2px solid var(--hot)}}
section{{padding:44px 0;border-bottom:1px solid var(--line)}}
.sum{{color:var(--soft);font-size:18px;margin-top:0}}
.two{{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr);gap:28px;align-items:start}}
video{{width:100%;border-radius:10px;background:#000;display:block}}
.len{{color:var(--soft);font-size:14px;margin:.4em 0}}
.todo{{aspect-ratio:16/9;border:2px dashed var(--line);border-radius:10px;display:grid;place-content:center;text-align:center;padding:20px;background:var(--card)}}
.blender{{background:var(--card);border-left:4px solid var(--hot);padding:10px 14px;border-radius:6px}}
ol.say{{padding-left:1.3em;margin:0}}ol.say li{{margin:0 0 .7em}}
table{{width:100%;border-collapse:collapse;background:var(--card);border-radius:10px;overflow:hidden}}
th,td{{text-align:left;padding:10px 12px;border-bottom:1px solid var(--line);vertical-align:top}}
th{{font-family:"Space Grotesk",sans-serif}}td:nth-child(2){{font-weight:600}}td:nth-child(3){{color:var(--soft)}}
.keys{{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:10px}}
.keys div{{display:flex;gap:12px;align-items:center;background:var(--card);padding:10px 12px;border-radius:8px}}
kbd{{font:600 14px "Space Grotesk",sans-serif;background:var(--ink);color:var(--bg);padding:4px 8px;border-radius:6px;white-space:nowrap}}
ul.miss li{{margin-bottom:.6em}}code{{overflow-wrap:anywhere;background:var(--card);padding:2px 5px;border-radius:4px}}
footer{{padding:28px 20px 48px;color:var(--soft);font-size:14px}}
@media(max-width:600px){{table{{font-size:13px}}.stack thead{{display:none}}.stack tr{{display:grid;padding-block:10px}}.stack td{{display:flow-root;border:0;padding:3px 0;padding-inline-start:8em;text-align:start}}.stack td::before{{content:attr(data-l);float:inline-start;width:7.5em;margin-inline-start:-8em;white-space:normal;font-weight:400;color:var(--soft)}}}}
</style></head><body>
<header><div class="hero">
 <div><h1>Animate in ovRig: a beginner's course</h1>
 <p>The 80.lv pick of Blender's best course for complete beginners, redone for ovRig: keyframes, the timeline and the graph editor, in {length}.</p>
 <p>You'll animate the little cube character from the Blender course, and squash and stretch it by scaling it, as Ryan does. In ovRig it's a cube rig with one control, Cube, that has the same nine channels as Blender's cube and its pivot at its base.</p>{note}</div>
 <svg class="tl" viewBox="0 0 520 300" role="img" aria-label="A curve through three keys over a timeline">
  <rect x="0" y="0" width="520" height="300" rx="14" fill="#0c3242"/>
  <g stroke="#174a5e">{''.join(f'<line x1="{30+i*46}" y1="30" x2="{30+i*46}" y2="230"/>' for i in range(11))}</g>
  <path d="M30 200 C 120 200, 170 60, 240 60 S 400 140, 490 140" fill="none" stroke="#ff2e7e" stroke-width="5"/>
  <path d="M190 60 L290 60" stroke="#dff1f7" stroke-width="2"/><circle cx="190" cy="60" r="5" fill="#dff1f7"/><circle cx="290" cy="60" r="5" fill="#dff1f7"/>
  <g fill="#dff1f7">{''.join(f'<rect x="{x-8}" y="{y-8}" width="16" height="16" transform="rotate(45 {x} {y})"/>' for x, y in [(30,200),(240,60),(490,140)])}</g>
  <rect x="0" y="244" width="520" height="56" fill="#06222e"/>
  <g fill="#ff2e7e">{''.join(f'<rect x="{x-6}" y="262" width="12" height="12" transform="rotate(45 {x} 268)"/>' for x in (30,240,490))}</g>
  <rect x="330" y="248" width="3" height="48" fill="#dff1f7"/>
  <text x="30" y="292" fill="#9fbac4" font-size="13" font-family="Inter,sans-serif">1</text>
  <text x="460" y="292" fill="#9fbac4" font-size="13" font-family="Inter,sans-serif">100</text>
 </svg>
</div></header>
<nav><div class="scroll"><a href="#setup">Setup</a>{nav}<a href="#map">Blender to ovRig</a><a href="#keys">Keys</a><a href="#missing">Not yet in ovRig</a></div></nav>
<main>
<section id="setup"><h2>Open the cube shot</h2>
<p>The course comes with a cube rig and two shots, in the <code>ovrig/tutorial-kit</code> branch of usdRig. From the root of that checkout, open the first shot in ovRig's Animate workspace:</p>
<p><code>ovrig --layer ovrig/tutorial/starter/CubeFirstShot.usda --workspace animate</code></p>
<p>It holds the cube on a floor, with a wall for lesson 3, and runs from frame 1 to 250 at 24 frames a second, like a new Blender file. The exercise has its own shot, an open floor for the cube's hops, frames 0 to 110:</p>
<p><code>ovrig --layer ovrig/tutorial/starter/CubeJumpShot.usda --workspace animate</code></p>
<p>The cube rig is <code>CubeRig.usda</code>: a red 2 by 2 by 2 cube, the size of Blender's default cube, with bevelled edges and two big oval eyes on its front, like Ryan's. Its one control, Cube, carries the body and the eyes. Its pivot is the middle of the cube's base, where Ryan put his cube's origin, so it turns about its feet and squashes and stretches from the floor when you scale it.</p></section>
{body}
<section id="map"><h2>Blender to ovRig</h2>
<table class="stack"><thead><tr><th>In Blender</th><th>In ovRig</th><th>Note</th></tr></thead><tbody>{rows}</tbody></table></section>
<section id="keys"><h2>The keys you used</h2><div class="keys">{keys}</div></section>
<section id="missing"><h2>Not yet in ovRig</h2><ul class="miss">{missing}</ul></section>
</main>
<footer>Based on ovRig's ovrig/app-icon branch (stack tip on 11 December 2026). Blender steps follow Ryan King Art's beginner animation tutorial, as featured by 80.lv.</footer>
</body></html>"""
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "index.html"), "w", encoding="utf-8") as f:
        f.write(page)
    print(os.path.join(a.out, "index.html"), "draft" if draft else "with videos")


if __name__ == "__main__":
    main()
