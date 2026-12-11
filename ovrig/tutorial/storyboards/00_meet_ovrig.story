title: Before you start: meet ovRig
blender: Blender's tutorial starts with the default cube in a new scene.
summary: Open the starter shot, find the viewport, the timeline and the cube-shaped hand control, and learn to look around.
# Setup, not recorded: let the rig load and frame the whole arm.
wait 40
key f
wait 10
rec on
hold 20
say: Welcome to ovRig. In this short course you'll make your first animation, the same way Blender's famous beginner tutorial does with a cube.
say: The big area is the viewport. The strip along the bottom is the timeline. Every tool in ovRig lives in one of these two places, so there are no extra windows to hunt for.
say: In Blender you animate objects. In ovRig you animate the controls of a rig. This arm has a hand control that is drawn as a small cube, so it will be our cube for the whole course.
hover $HAND
hold 30
say: To look around, hold Alt and drag with the left mouse button to orbit, the middle button to pan, and the right button to zoom. Press F at any time to frame what you're working on.
dragby $ORBIT 0.12 0.0 40 alt
hold 10
key f
hold 30
