title: Lesson 1: Your first keyframes
blender: In Blender you select the cube, press I and choose Location to insert a keyframe, change frame, move the cube and press I again.
summary: Select the hand control, move it with the gizmo and press S to set a key on three frames.
wait 40
key f
wait 10
rec on
hold 15
say: A keyframe stores where a control is at one moment in time. Give the computer a few of them, and it works out every frame in between.
say: First, select the hand. Click right on its cube-shaped wire. The control turns highlighted, and its channels appear in the little panel beside it.
click $HAND
hold 20
say: Press W for the move tool. Arrows appear on the control, one for each direction.
key w
hold 20
say: We're on the first frame, 1001. Press S to set a key. A mark appears in the key lane on the timeline. That's your first keyframe. In Blender this is the I key.
key s
hold 30
say: Now click on the timeline at frame 1024, halfway through the shot.
click 0.4895 1.012
hold 15
say: Drag the up arrow to lift the hand, then press S again.
dragby $GY_REST 0.0 -0.18 30
hold 10
key s
hold 25
say: Go to the last frame, 1048. Drag the sideways arrow to swing the hand across, and press S one more time.
click 0.9925 1.012
hold 15
dragby $GX_UP -0.15 0.0 30
hold 10
key s
hold 25
say: Press Home to jump back to the start, then step through the shot with the right arrow key. ovRig fills in every frame between your three keys.
key home
hold 10
step 47
hold 20
say: One difference from Blender: ovRig has no auto keying yet, so press S after every pose you want to keep.
hold 20
