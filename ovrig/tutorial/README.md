# ovRig beginner course: recording kit

Everything here runs on the RTX 4090 PC (Windows). Nothing is sent anywhere
until the last step publishes the page.

Published draft page (republish to this slug with the videos):
`bb779164-8de6-4cea-b48b-dfe021a3a836`

## What is in the kit

| Path | What it is |
| --- | --- |
| `starter/ArmFirstShot.usda` | An empty shot of `examples/ArmRig.usda`, 1001 to 1048 at 24 fps, IK on, no keys |
| `storyboards/0*.story` | The five lessons: ovRig script commands plus `say:` narration lines |
| `storyboards/calibrate.story.txt` | A short run that saves stills for measuring screen points |
| `calib.txt` | Screen points the storyboards use. **Placeholders until measured.** |
| `tools/expand.py` | Storyboards to one `--script` run that saves a frame per step, plus the cursor and caption track |
| `tools/narrate.py` | Narration WAVs with a local voice: Windows SAPI (no install), Kokoro or Piper |
| `tools/assemble.py` | Frames + track + WAVs to one MP4 per lesson (Pillow, ffmpeg) |
| `tools/make_page.py` | The tutorial page, with videos once they exist |

## Steps

1. **Build.** Use a checkout of `ovrig/tutorial-kit` (the stack tip, PR #202's
   `ovrig/app-icon`, plus this folder) built
   with `native-scene` and the ovrtx backend, set up the way
   `D:\work\usdRig\ovrtx-smoke-wt\run_ovrig_biped.bat` sets up the biped run.
2. **Starter shot.** `ovrig/tutorial/starter/ArmFirstShot.usda` references
   `examples/ArmRig.usda` in place; nothing to copy.
3. **Calibrate.** All commands from the checkout root, with `KIT` standing for
   `ovrig/tutorial`. Keep `build/`, `site/` and the frames out of git:
   ```
   python KIT/tools/expand.py --calib KIT/calib.txt --frames D:/ovrig_frames --out D:/ovrig_calib KIT/storyboards/calibrate.story.txt
   mkdir D:\ovrig_frames\calibrate.story
   ovrig --layer ovrig/tutorial/starter/ArmFirstShot.usda --size 1600x900 --workspace animate --script D:/ovrig_calib/course.script
   ```
   Look at the saved stills and set each point in `calib.txt` (fractions of
   the viewport; the timeline starts at y = 1.0). Points that depend on
   earlier steps (`GX_UP`, `GY_1036`, `GE_*`) are easiest to measure from a
   first full run's frames: run step 4, look at the frame before each drag,
   fix the point, run again.
4. **Record.**
   ```
   python KIT/tools/expand.py --calib KIT/calib.txt --frames D:/ovrig_frames --out KIT/build KIT/storyboards/0*.story
   for %s in (00_meet_ovrig 01_keyframes 02_timeline 03_graph_editor 04_exercise) do mkdir D:\ovrig_frames\%s
   ovrig --layer ovrig/tutorial/starter/ArmFirstShot.usda --size 1600x900 --workspace animate --script KIT/build/course.script
   ```
   About 1,800 frames of 1600x900 PPM, near 8 GB. Check that the drags hit
   the gizmo arrows and the graph editor keys before going on.
5. **Narrate.** `python KIT/tools/narrate.py --engine sapi KIT/build/narration.json KIT/build/voice`
   (or `--engine kokoro` on the GPU once Kokoro is installed).
6. **Assemble.** `python KIT/tools/assemble.py --frames D:/ovrig_frames --build KIT/build --voice KIT/build/voice --out KIT/site`
7. **Page.** `python KIT/tools/make_page.py --build KIT/build --out KIT/site`, then
   republish slug above with `index.html`, every `*.mp4` and `*.jpg` in `site`.

## Known gaps to check while recording

- Playback is shown by stepping frames (`play N`), because ovRig's playback
  runs on the wall clock and saving every frame would make it uneven.
- `command` steps (Flat tangents, Oscillate, Motion trail) run the command
  directly and show a caption naming the right-click menu path. Replace them
  with real `menu` steps once the wedge positions are measured.
- The gizmo arrows' screen positions move with the hand, so `GX_UP` and
  `GY_1036` must be measured at the frame each drag starts.
