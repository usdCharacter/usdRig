# ovRig beginner course: recording kit

Everything here runs on the RTX 4090 PC (Windows). Nothing is sent anywhere
until the last step publishes the page.

Published draft page (republish to this slug with the videos):
`bb779164-8de6-4cea-b48b-dfe021a3a836`

The course follows Ryan King Art's beginner Blender tutorial (featured by
80.lv): you animate a cube. In ovRig that cube is a small rig.

## What is in the kit

| Path | What it is |
| --- | --- |
| `starter/CubeRig.usda` | The cube character: a 2 x 2 x 2 cube with two eyes on its front. Control `Cube` has avars tx ty tz, rx ry rz, sx sy sz (Blender's Location, Rotation and Scale). Its child `Squash`, the blue arrow above the head, squashes and stretches the cube with its sy (0.2 to 2), keeping the volume, through blend shapes on the body and eyes |
| `starter/CubeFirstShot.usda` | Lessons 0 to 3: the cube on a floor with a wall to its right, frames 1 to 250 at 24 fps, no keys |
| `starter/CubeJumpShot.usda` | Lesson 4, the exercise: the cube, a floor and a platform, frames 1 to 215 |
| `storyboards/0*.story` | The five lessons: ovRig script commands, cube and timeline commands, and `say:` narration |
| `storyboards/calibrate.story.txt` | A short run that saves stills for checking the computed screen points |
| `calib.txt` | Overrides for the computed layout, and the two graph editor points to measure |
| `tools/expand.py` | Storyboards to `--script` runs that save a frame per step, plus the cursor and caption track |
| `tools/narrate.py` | Narration WAVs with a local voice: Windows SAPI (no install), Kokoro or Piper |
| `tools/assemble.py` | Frames + track + WAVs to one MP4 per lesson (Pillow, ffmpeg) |
| `tools/make_page.py` | The tutorial page, with videos once they exist |

Both shots author empty curves on the nine avars of `Cube` and of `Squash`,
so S writes curve keys the timeline and graph editor show, not time samples.

## How the storyboards find things on screen

The lessons work in a straight front view: lesson 0 Alt-drags the default
camera (yaw 30, pitch 15) by 100 px and -50 px, which makes yaw and pitch 0.
ovRig frames the shot's bounding box when it opens, so with the box given on
each lesson's `view:` line `expand.py` works out where the cube's centre is
on screen. `moveto X Y` drags the move gizmo's centre square from there,
`turn D` drags the rotate gizmo's outer view ring (96 px) by D degrees, and
`frame`, `slidekey` and `rangeend` use the timeline's layout (12 px insets,
22 px ruler, 16 px lanes and range bar). The numbers come from the ovRig
source and are listed in `DEFAULTS` at the top of `expand.py`; any of them
can be overridden in `calib.txt`.

## Steps

1. **Build.** Use a checkout of `ovrig/tutorial-kit` (the stack tip, PR #202's
   `ovrig/app-icon`, plus this folder) built with `native-scene` and the
   ovrtx backend, set up the way
   `D:\work\usdRig\ovrtx-smoke-wt\run_ovrig_biped.bat` sets up the biped run.
2. **Check the layout.** All commands from the checkout root, with `KIT`
   standing for `ovrig/tutorial`. Keep `build/`, `site/` and the frames out
   of git:
   ```
   python KIT/tools/expand.py --calib KIT/calib.txt --frames D:/ovrig_frames --out D:/ovrig_calib KIT/storyboards/calibrate.story.txt
   mkdir D:\ovrig_frames\calibrate.story
   ovrig --layer KIT/starter/CubeFirstShot.usda --size 1600x900 --workspace animate --script D:/ovrig_calib/course.script
   ```
   In the saved stills, check that the view is straight on, that the move
   gizmo's centre square sits on the cube's centre before and after the
   move, and that frame 100 was picked. If the square is off, set
   `CUBE_FIX`; if the view isn't straight on, check `ORBIT_RATE` and the
   pitch direction. Then measure `GE_TX_KEY` and `GE_EMPTY` from the last
   still (the graph editor after A).
3. **Record.** Two runs, one per shot:
   ```
   python KIT/tools/expand.py --calib KIT/calib.txt --frames D:/ovrig_frames --out KIT/build KIT/storyboards/0*.story
   for %s in (00_meet_ovrig 01_keyframes 02_timeline 03_graph_editor 04_exercise) do mkdir D:\ovrig_frames\%s
   ovrig --layer KIT/starter/CubeFirstShot.usda --size 1600x900 --workspace animate --script KIT/build/course.script
   ovrig --layer KIT/starter/CubeJumpShot.usda --size 1600x900 --workspace animate --script KIT/build/exercise.script
   ```
   About 3,100 frames of 1600x900 PPM, near 13 GB. Check that each drag
   moved the cube where the narration says before going on.
4. **Narrate.** `python KIT/tools/narrate.py --engine sapi KIT/build/narration.json KIT/build/voice`
   (or `--engine kokoro` on the GPU once Kokoro is installed).
5. **Assemble.** `python KIT/tools/assemble.py --frames D:/ovrig_frames --build KIT/build --voice KIT/build/voice --out KIT/site`
6. **Page.** `python KIT/tools/make_page.py --build KIT/build --out KIT/site`, then
   republish the slug above with `index.html`, every `*.mp4` and `*.jpg` in `site`.

## Known gaps to check while recording

- Playback is shown by stepping frames (`play N`), because ovRig's playback
  runs on the wall clock and saving every frame would make it uneven.
- `clickcube` clicks the wire box's edge and then selects `Cube` by name, so
  the lesson still works if the click lands on the mesh.
- New frames past the last key are assumed to hold the last key's pose
  (USD's held extrapolation); `expand.py` tracks the cube that way.
- The squash and stretch has not run in the real app yet. On the first run
  of lesson 4, check that scaling the blue arrow in Y squashes the body and
  the eyes together about the base, and that the cube keeps its rest shape
  while the arrow's Y scale is 1. If the shapes don't move, the blend inputs'
  connection to `Squash.avars:sy` is the place to look.
- `clicksquash` clicks the middle of the arrow and then selects `Squash` by
  name. `squashto V` starts its drag 60 px up the scale gizmo's Y handle,
  which pivots at the cube's base; the cube's place on each squash frame is
  given by `cubeat` in the storyboard.
- Lesson 4's squash pass at frame 29 assumes the cube is about halfway
  between its keys on 24 and 34 (x near 4.5). A few pixels off there do not
  change the squash amount much.
