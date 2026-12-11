title: Lesson 4: Practice exercise
blender: Ryan blocks out three hops and a spin with a pose every 6 frames, squashing and stretching the cube with scale, then retimes the keys and polishes them with extra stretch keys.
summary: Open the jump shot and work in Ryan's three passes: block the cube's hops with a pose every 6 frames, squashing and stretching it with the scale tool, retime the keys on the timeline, then add stretch keys at take-off and before landing.
run: exercise
view: -3 0 -4 17 2 4
range: 0 110
cube: 0 0
# Setup, not recorded: this lesson is its own run of the app, on CubeJumpShot.usda.
wait 40
rec on
hold 15
say: Time to put it all together, and this time try it yourself as you watch. The cube makes the same moves as in Ryan's exercise: two hops, a slide, and two jumps where it turns to look around.
say: We'll work in Ryan's three passes: first block out the poses, then fix the timing, then polish. Turn to the front view, then click the cube to select it.
orbitfront
hold 10
key f
hold 10
clickcube
hold 10
say: Ryan switches Blender's gizmo to Local, so a tilted cube stretches along its own up. In ovRig, press L to change the gizmo's orientation from World to Object. It's the same thing.
key l
hold 15
caption: Pass 1: blocking
say: Pass one is blocking. Like Ryan, we'll make a pose every 6 frames, starting on frame 0. Press S to key the cube where it stands.
key s
hold 15
say: Frame 6 is the anticipation: the cube crouches before it jumps. Press R for the scale tool. Drag the centre box out to make the cube wider, then drag the green Y handle down to make it shorter. Shorter and wider keeps its volume, so it reads as a squash. Key it.
frame 6
hold 5
key r
hold 5
scaleto 1.25 0.65
hold 5
key s
hold 15
say: Frame 12 is the cube in the air. Press W and move it up and forward. Press E and drag the outer ring to lean it forward. Then press R, drag the centre box in to make it thinner, and drag the Y handle up to stretch it. Key it.
frame 12
hold 5
key w
moveto 2.5 2.5
hold 5
key e
turn -25
hold 5
key r
scaleto 0.85 1.35
hold 5
key s
hold 15
say: On frame 18 it's coming down. Move it forward and down, and lean it back so its feet land first. Key it.
frame 18
hold 5
key w
moveto 4.3 1.2
key e
turn 40
hold 5
key s
hold 15
say: Frame 24 is the landing. Put it on the ground, stand it up straight, and squash it flat like jelly. Key it.
frame 24
hold 5
key w
moveto 5 0
key e
turn -15
key r
scaleto 1.3 0.6
hold 5
key s
hold 15
say: The second hop is the same again. On frame 30, up, forward and stretched. On frame 36, coming down, leaning back. On frame 42, landed and squashed. Key each one.
frame 30
hold 5
key w
moveto 7.5 2.5
key e
turn -25
key r
scaleto 0.8 1.4
key s
hold 10
frame 36
hold 5
key w
moveto 9.3 1.2
key e
turn 40
key r
scaleto 0.8 1.45
key s
hold 10
frame 42
hold 5
key w
moveto 10 0
key e
turn -15
key r
scaleto 1.35 0.55
key s
hold 15
say: On frame 48 it slides a little further and springs back to its normal size. Ryan clears the scale with Alt S. In ovRig, drag the centre box and the Y handle back until the readout says about 1. Key it.
frame 48
hold 5
key w
moveto 10.5 0
key r
scaleto 1 1
hold 5
key s
hold 15
say: Frame 54 is a pause, so it's the same pose. Hold Shift and middle-drag the key on 48 to 54 to copy it.
slidekey 48 54 copy
hold 15
say: Now the third jump. On frame 60, crouch. On frame 66, jump up and stretch, and turn it to look around. Ryan turns it about its vertical axis from the top view. In ovRig, press E and drag sideways inside the ball, away from the rings. That's the trackball, and a sideways drag turns the cube about the vertical.
frame 60
hold 5
scaleto 1.25 0.65
key s
hold 10
frame 66
hold 5
key w
moveto 11.2 2
key e
spin 35
hold 5
key r
scaleto 0.85 1.35
key s
hold 15
say: On frame 72 it lands, turned a little further, and squashes. On frame 78 it springs back, and on frame 84 it holds, so copy 78 to 84.
frame 72
hold 5
key w
moveto 11.8 0
key e
spin 15
key r
scaleto 1.3 0.6
key s
hold 10
frame 78
hold 5
scaleto 1 1
key s
hold 10
slidekey 78 84 copy
hold 15
say: The last jump turns it back the other way. Crouch on 90, up and stretched on 96, land and squash on 102, and spring back on 108.
frame 90
hold 5
scaleto 1.25 0.65
key s
hold 10
frame 96
hold 5
key w
moveto 12.6 2
key e
spin -60
key r
scaleto 0.85 1.35
key s
hold 10
frame 102
hold 5
key w
moveto 13.2 0
key e
spin -20
key r
scaleto 1.3 0.6
key s
hold 10
frame 108
hold 5
scaleto 1 1
key s
hold 15
say: Ryan sets his blocking keys to Constant with T, so each pose pops to the next. ovRig's T works on one key at a time in the graph editor, so we'll keep the keys smooth and play it back.
key home
hold 5
play 108
hold 20
caption: Pass 2: timing
say: Pass two is timing. Everything happens at the same even pace, every 6 frames. Ryan sets his end frame to 100, so drag the end of the range in to 100.
rangeend 100
hold 15
say: Now slide the keys to new frames with the middle mouse button. The jumps get quicker and the pauses get longer. Start with the first jump: 12 goes to 14, the crouch on 6 goes to 10, and 18 to 17.
slidekey 12 14
hold 3
slidekey 6 10
hold 3
slidekey 18 17
hold 10
say: Then work along to the right. 24 to 19, 30 to 22, 36 to 25, 42 to 28 and 48 to 32. The pause key on 54 goes to 38, so the cube waits longer.
slidekey 24 19
hold 3
slidekey 30 22
hold 3
slidekey 36 25
hold 3
slidekey 42 28
hold 3
slidekey 48 32
hold 3
slidekey 54 38
hold 10
say: The third jump: 60 to 41, 66 to 47, 72 to 51 and 78 to 55, and its pause key on 84 goes to 64.
slidekey 60 41
hold 3
slidekey 66 47
hold 3
slidekey 72 51
hold 3
slidekey 78 55
hold 3
slidekey 84 64
hold 10
say: The last jump: 90 to 67, 96 to 72, 102 to 76 and 108 to 82.
slidekey 90 67
hold 3
slidekey 96 72
hold 3
slidekey 102 76
hold 3
slidekey 108 82
hold 10
say: Like Ryan, give it a moment of stillness before it starts. Hold Shift and middle-drag the key on 0 to 8, so nothing happens until frame 8. Then play it.
slidekey 0 8 copy
hold 10
key home
hold 5
play 99
hold 20
caption: Pass 3: polish
say: Pass three is polish. Ryan adds a stretch just as the cube leaves the ground. Copy the crouch key on 10 to 11, go to frame 11, and stretch the cube up: thinner and taller. Key it.
slidekey 10 11 copy
hold 5
frame 11
cubeat 0 0 0 0 1.25 0.65
hold 5
scaleto 0.9 1.25
hold 5
key s
hold 15
say: Do the same for the other take-offs. Copy 19 to 20, 41 to 43 and 67 to 69, and stretch the cube on each one.
slidekey 19 20 copy
frame 20
cubeat 5 0 0 0 1.3 0.6
scaleto 0.9 1.25
key s
hold 10
slidekey 41 43 copy
frame 43
cubeat 10.5 0 0 0 1.25 0.65
scaleto 0.9 1.25
key s
hold 10
slidekey 67 69 copy
frame 69
cubeat 11.8 0 0 50 1.25 0.65
scaleto 0.9 1.25
key s
hold 15
say: The cube also needs to stretch just before it lands. Copy the landing key on 51 to 49. On frame 49, lift it back up a little and stretch it. Key it. Do the same for the last landing: copy 76 to 74 and lift and stretch it there.
slidekey 51 49 copy
frame 49
cubeat 11.8 0 0 50 1.3 0.6
hold 5
key w
moveto 11.6 0.8
key r
scaleto 0.85 1.35
hold 5
key s
hold 10
slidekey 76 74 copy
frame 74
cubeat 13.2 0 0 -30 1.3 0.6
key w
moveto 13 0.8
key r
scaleto 0.85 1.35
key s
hold 15
say: Last, Ryan makes the squash on the second landing come a frame sooner. Slide the key on 28 to 27.
slidekey 28 27
hold 15
say: Press G to see your work as curves, and A to frame them all. The scale curves dip at every crouch and landing and peak at every take-off. Press G again to close it.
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
