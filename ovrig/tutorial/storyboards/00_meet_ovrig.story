title: Before you start: meet ovRig
blender: Ryan's tutorial animates a little cube character: he moves, turns and scales the cube object itself, and squashes and stretches it with scale.
summary: Open the cube shot, meet the cube character's one control, Cube, with its pivot at the middle of its base like Ryan's cube, and turn the view to look at it straight from the front.
run: course
view: -6 0 -3 6 4 3
range: 1 250
cube: 0 0
# Setup, not recorded: let the shot load. ovRig frames the whole shot when it opens.
wait 40
rec on
hold 20
say: Welcome to ovRig. In this short course you'll make your first animation the same way Ryan King Art's beginner Blender tutorial does: by making a simple cube move.
say: The big area is the viewport, and the strip along the bottom is the timeline. Everything in this course happens in those two places.
say: Ryan's tutorial animates a little red cube character with two big eyes. ovRig animates rigs, so this shot opens with the same cube as a rig. The wire box around it is its one control, called Cube. Selecting it is like selecting Ryan's cube object.
hovercube
hold 25
say: Like Blender's cube, the Cube control has nine channels: location, rotation and scale, each along X, Y and Z. Those are the channels you'll key.
hold 20
say: Its pivot is the middle of its base, where Ryan put his cube's origin. So the cube turns about its feet, and when you scale it, it grows from the floor. Squash and stretch is just scale, the way Ryan does it: shorter and wider to squash, taller and thinner to stretch.
hold 30
say: To look around, hold Alt and drag. The left button orbits, the middle button pans and the right button zooms. Press F at any time to frame the whole shot again.
say: Animating is easiest in a straight-on view, like the side views Ryan uses in Blender. Hold Alt and drag with the left button until you're looking at the cube from the front.
orbitfront
hold 20
key f
hold 30
