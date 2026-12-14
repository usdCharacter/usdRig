title: Lesson 4: Practice exercise
blender: Blender's tutorial ends with a follow-along exercise that uses everything so far.
summary: Add a fourth key, smooth it in the graph editor, make the curves repeat, and check the path with a motion trail.
# Setup, not recorded: the course records in one run, so the keys from lessons 1 to 3 are still here.
select HandIK
wait 5
rec on
hold 15
say: Time to put it all together, and this time try it yourself as you watch.
say: Click the timeline at frame 1036. Lift the hand a little higher and press S. Your shot now has four keys and a small overshoot before the hand settles.
click 0.7410 1.012
hold 10
dragby $GY_1036 0.0 -0.1 25
hold 10
key s
hold 20
say: Open the graph editor with G, press A to see everything, and give the new key flat tangents so the overshoot eases in and out.
key g
hold 10
key a
hold 15
click $GE_KEY_1036
hold 10
command graph_editor.tangent.flat
caption: Right-click > Tangents > Flat
hold 25
say: Now right-click, and under After last key choose Oscillate. Past the last key, the curves play the move backward and then forward again. It's like Blender's Cycles modifier, and you'll see it as soon as your shot runs longer than its keys.
command graph_editor.post.oscillate
caption: Right-click > After last key > Oscillate
hold 30
key g
hold 10
say: To see the path the hand takes, turn on its motion trail from the right-click menu. Each dot is one frame, and you can drag a dot to fix that frame.
command onion_skin.trails
caption: Right-click > Motion trail
hold 40
say: Press Space to play it back. That's keyframes, the timeline and the graph editor, which is everything Blender's beginner course covers. Next, try the same tools on the biped character.
key space
step 48
key space
hold 30
