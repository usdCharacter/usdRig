title: Lesson 4: Practice exercise
blender: Ryan's exercise builds a scene with a floor and a platform, then animates the cube jumping, landing, sliding, pausing and jumping up onto the platform, with Auto Keying on.
summary: Open the jump shot and animate the cube's two jumps, its slides and its pauses, then look at the result in the graph editor.
run: exercise
view: -3 0 -4 17 2 4
range: 1 215
cube: 0 1
# Setup, not recorded: this lesson is its own run of the app, on CubeJumpShot.usda.
wait 40
rec on
hold 15
say: Time to put it all together, and this time try it yourself as you watch. This shot has a floor and a platform, like Ryan's exercise scene.
say: Turn to the front view first, then select the cube and press W.
orbitfront
hold 10
key f
hold 10
clickcube
hold 10
key w
hold 15
say: Ryan's exercise runs to frame 215. We'll animate the first 100 frames, so drag the end of the range in to 100.
rangeend 100
hold 15
say: On frame 1, press S to key the cube where it stands.
key s
hold 20
say: Frame 12 is the top of the first jump. Move the cube up and forward, tip it forward with the rotate tool, and key it.
frame 12
hold 5
moveto 2 3.5
hold 5
key e
turn -45
hold 5
key w
key s
hold 15
say: Frame 24 is the landing. Bring it down a little further on, finish the tip, and key it.
frame 24
hold 5
moveto 4 1
hold 5
key e
turn -45
hold 5
key w
key s
hold 15
say: On frame 34, slide it a little more and key it. Then hold Shift and middle-drag that key to frame 44, so the cube pauses before the big jump.
frame 34
hold 5
moveto 5 1
key s
hold 10
slidekey 34 44 copy
hold 15
say: Frame 56 is the top of the big jump, and frame 68 lands the cube on the platform. Move, tip and key each one.
frame 56
hold 5
moveto 8 5.5
key e
turn -45
key w
key s
hold 10
frame 68
hold 5
moveto 11 3
key e
turn -45
key w
key s
hold 15
say: On frame 78, slide it along the platform and key it, then copy that key to frame 90 for a last pause.
frame 78
hold 5
moveto 12 3
key s
hold 10
slidekey 78 90 copy
hold 15
say: Press G to see your work as curves. The two bumps in the up and down curve are the jumps. Press G again to close it.
key g
hold 5
key a
hold 40
key g
hold 10
say: Press Home and play it back.
key home
hold 5
play 99
hold 20
say: That's keyframes, the timeline and the graph editor, everything Blender's beginner course covers that ovRig has today. Ryan's video also animates a camera and a material and renders a video file, and ovRig can't do those yet.
hold 30
