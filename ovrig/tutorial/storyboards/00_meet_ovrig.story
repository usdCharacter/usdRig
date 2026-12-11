title: Before you start: meet ovRig
blender: Blender starts every new file with a cube, and Ryan's tutorial animates that cube.
summary: Open the cube shot, meet the cube rig and its nine channels, and turn the view to look at the cube straight from the front.
run: course
view: -6 0 -3 6 4 3
range: 1 250
cube: 0 1
# Setup, not recorded: let the shot load. ovRig frames the whole shot when it opens.
wait 40
rec on
hold 20
say: Welcome to ovRig. In this short course you'll make your first animation the same way Ryan King Art's beginner Blender tutorial does: by making a simple cube move.
say: The big area is the viewport, and the strip along the bottom is the timeline. Everything in this course happens in those two places.
say: Blender opens with a cube you can animate straight away. ovRig animates rigs, so this shot opens with a cube rig. It has one control, drawn as the wire box around the cube.
hovercube
hold 25
say: Like Blender's cube, the control has nine channels: location, rotation and scale, each along X, Y and Z. Those are the channels you'll key.
hold 20
say: To look around, hold Alt and drag. The left button orbits, the middle button pans and the right button zooms. Press F at any time to frame the whole shot again.
say: Animating is easiest in a straight-on view, like the side views Ryan uses in Blender. Hold Alt and drag with the left button until you're looking at the cube from the front.
orbitfront
hold 20
key f
hold 30
