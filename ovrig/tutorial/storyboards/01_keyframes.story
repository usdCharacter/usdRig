title: Lesson 1: Your first keyframes
blender: Ryan keys the cube on frame 1 with I and Location, Rotation and Scale, goes to frame 100, moves it with G, turns it with R and keys it again.
summary: Select the cube, key it on frame 1, slide and turn it on frame 100, key it again, and play it back.
rec on
hold 15
say: A keyframe stores where the cube is at one moment in time. Give ovRig a few of them, and it works out every frame in between.
say: First, click the cube's wire box to select it. Its outline lights up.
clickcube
hold 20
say: We're on frame 1. Press S to set a key. ovRig keys all nine channels at once, the same as Blender's Location, Rotation and Scale. A mark appears on the timeline. In Blender, this is the I key.
key s
hold 30
say: Now click frame 100 on the timeline.
frame 100
hold 15
say: Press W for the move tool, which is G in Blender. The small square in the middle of the arrows sits at the middle of the cube's base, which is its pivot. Drag it up a little and over toward the wall, so the cube has room to tip over next to it.
key w
hold 10
moveto 3 1
hold 15
say: Press E for the rotate tool, which is R in Blender. Drag the outer ring to tip the cube a quarter turn onto its side, as if it rolled there. It turns about the middle of its base, like Ryan's cube.
key e
hold 10
turn -90
hold 15
say: Press S to key the new pose. One more key to remember: R is scale in ovRig, the job S does in Blender, because S is busy setting keys.
key s
hold 25
say: Press Home to go back to frame 1, then play it. ovRig fills in every frame between your two keys.
key home
hold 10
play 99
hold 20
say: In Blender you can key a single channel, such as rotation only. In ovRig, S always keys all nine. To key one curve, use the I key in the graph editor, which comes in lesson 3.
hold 20
