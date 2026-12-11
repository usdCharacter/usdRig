title: Lesson 4: Practice exercise
blender: Ryan's exercise builds a scene with a floor and a platform, then animates the cube jumping, landing, sliding, pausing and jumping up onto the platform, squashing and stretching as it goes.
summary: Open the jump shot and animate the cube's two flipping jumps, its slides and its pauses with the Cube control, then add squash and stretch with the Squash control and reuse it for the second jump.
run: exercise
view: -3 0 -4 17 2 4
range: 1 215
cube: 0 1
# Setup, not recorded: this lesson is its own run of the app, on CubeJumpShot.usda.
wait 40
rec on
hold 15
say: Time to put it all together, and this time try it yourself as you watch. This shot has a floor and a platform, like Ryan's exercise scene.
say: We'll work in two passes, the way animators do: first the cube's jumps with the Cube control, then the squash and stretch with the Squash control. Turn to the front view, then select the cube and press W.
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
say: On frame 1, press S to key the cube where it stands. Then hold Shift and middle-drag that key to frame 6, so the cube waits a moment before it jumps.
key s
hold 10
slidekey 1 6 copy
hold 15
say: Frame 14 is the top of the first jump. Move the cube up and forward, then press E and turn it half a turn, so it flips. Key it.
frame 14
hold 5
moveto 2 3.5
hold 5
key e
turn -180
hold 5
key w
key s
hold 15
say: Frame 24 is the landing. Bring it down a little further on, turn the other half of the flip so it lands on its feet, and key it.
frame 24
hold 5
moveto 4 1
hold 5
key e
turn -180
hold 5
key w
key s
hold 15
say: On frame 34, slide it a little more and key it. Then copy that key to frame 46, so the cube pauses before the big jump.
frame 34
hold 5
moveto 5 1
key s
hold 10
slidekey 34 46 copy
hold 15
say: Frame 58 is the top of the big jump, and frame 70 lands the cube on the platform. Move, flip and key each one.
frame 58
hold 5
moveto 8 5.5
key e
turn -180
key w
key s
hold 10
frame 70
hold 5
moveto 11 3
key e
turn -180
key w
key s
hold 15
say: On frame 80, slide it along the platform and key it, then copy that key to frame 92 for a last pause.
frame 80
hold 5
moveto 12 3
key s
hold 10
slidekey 80 92 copy
hold 15
say: Now the second pass: squash and stretch. Go to frame 1, click the blue arrow above the cube to select the Squash control, and press R for the scale tool. Press S to key it at its rest size.
frame 1
cubeat 0 1 0
squashat 1
hold 5
clicksquash
hold 5
key r
hold 5
key s
hold 15
say: On frame 6, just before it jumps, drag the green Y handle down to squash the cube to about 0.6, and key it. See how it gets wider as it gets shorter, so it keeps its weight.
frame 6
cubeat 0 1 0
hold 5
squashto 0.6
hold 5
key s
hold 15
say: At the top of the jump, on frame 14, drag the handle up to stretch it to about 1.2, and key it.
frame 14
cubeat 2 3.5 -180
hold 5
squashto 1.2
hold 5
key s
hold 15
say: On frame 24 it hits the ground, so squash it back to 0.6 and key it. On frame 29, let it spring back to 1 and key that too.
frame 24
cubeat 4 1 -360
hold 5
squashto 0.6
key s
hold 10
frame 29
cubeat 4.5 1 -360
hold 5
squashto 1
key s
hold 15
say: The big jump needs the same squash and stretch, so copy the keys instead of making them again. Hold Shift and middle-drag the key on 29 to 40, then 6 to 46, 14 to 58, 24 to 70 and 29 to 75.
slidekey 29 40 copy
hold 5
slidekey 6 46 copy
hold 5
slidekey 14 58 copy
hold 5
slidekey 24 70 copy
hold 5
slidekey 29 75 copy
hold 15
say: Press G to see your work as curves. The dips in the squash curve are the landings and take-offs. Press G again to close it.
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
say: That's keyframes, the timeline, the graph editor and squash and stretch, everything Blender's beginner course covers that ovRig has today. Ryan's video also animates a camera and a material and renders a video file, and ovRig can't do those yet.
hold 30
