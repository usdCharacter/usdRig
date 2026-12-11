title: Lesson 3: The graph editor
blender: Ryan opens the Graph Editor, moves keys with G, drags handles so the cube hits a wall and stops dead, and uses T to pick Constant, Linear or Bezier interpolation.
summary: Open the graph editor, read the cube's curves, step through the tangent types, give the cube a hard stop at the wall, and delete a key.
# Setup, not recorded: the course records in one run, so the keys from lessons 1 and 2 are still here.
select Cube
wait 5
rec on
hold 15
say: Ryan's video animates a material next. ovRig can't edit materials yet, so we go straight to the graph editor.
say: The timeline shows when your keys are. The graph editor shows how the cube gets from one key to the next. Press G to open it over the viewport.
key g
hold 20
say: Press A to frame every curve. Each curve is one of the cube's channels. Time runs across the editor and the value runs up it.
key a
hold 30
say: Click the key where the cube's sideways curve reaches the wall, on frame 100.
click $GE_TX_KEY
hold 25
say: Tangents decide how a curve leaves and enters a key. Press T to step through them: auto, spline, linear, flat and step. Step is Blender's Constant, linear is Linear, and auto and spline are Blender's Bezier.
key t
hold 20
key t
hold 20
key t
hold 20
key t
hold 20
key t
hold 20
say: Right now the cube slows down before it touches the wall. For a hard stop it has to arrive at full speed. Press T twice to make this key linear. The curve now runs straight into the key, so the cube hits the wall and stops dead, like Ryan's handle trick.
key t
hold 15
key t
caption: Linear
hold 30
say: Keys with spline or flat tangents have handles. Drag a handle's end to shape the curve yourself, and press B to let the two sides move on their own.
hold 20
say: Press Delete to remove the selected key, as X does in Blender. Control Z brings it back.
key delete
hold 20
key ctrl+z
hold 20
say: Right-click anywhere in the graph editor for the rest: insert keys with I, buffer curves to compare before and after, and the options. Press G again to close it.
menu $GE_EMPTY
hold 40
key escape
hold 10
key g
hold 15
say: Play it back and watch the cube hit the wall.
key home
hold 5
play 119
hold 25
