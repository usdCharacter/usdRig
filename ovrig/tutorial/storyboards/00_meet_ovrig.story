title: Before you start: meet ovRig
blender: Ryan's tutorial animates a cube with two eyes, moving, turning and squashing it.
summary: Open the cube shot, meet the cube character's two controls, Cube for moving and turning it and Squash for squash and stretch, and turn the view to look at it straight from the front.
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
say: Ryan's tutorial animates a little cube character with two eyes. ovRig animates rigs, so this shot opens with the same character as a cube rig. The wire box around it is its main control, called Cube.
hovercube
hold 25
say: Like Blender's cube, the Cube control has nine channels: location, rotation and scale, each along X, Y and Z. Those are the channels you'll key.
hold 20
say: The blue arrow above its head is the second control, called Squash. Scale it up and down and the cube squashes and stretches, eyes and all, and gets wider or thinner so it keeps its volume. You'll use it in the exercise.
hoversquash
hold 30
say: To look around, hold Alt and drag. The left button orbits, the middle button pans and the right button zooms. Press F at any time to frame the whole shot again.
say: Animating is easiest in a straight-on view, like the side views Ryan uses in Blender. Hold Alt and drag with the left button until you're looking at the cube from the front.
orbitfront
hold 20
key f
hold 30
