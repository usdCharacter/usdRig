title: Lesson 3: The graph editor
blender: Blender's Graph Editor shows each channel as a curve; you change interpolation with T and handle types with V.
summary: Open the graph editor, read the curves, change tangents for ease in and out, and edit handles.
# Setup, not recorded: the course records in one run, so the keys from lesson 1 are still here.
select HandIK
wait 5
rec on
hold 15
say: The timeline shows when your keys are. The graph editor shows how the motion gets from one key to the next. Press G to open it over the viewport.
key g
hold 20
say: Press A to frame every curve. Each curve is one channel of the hand: how far it has moved sideways, up and down, or forward and back. Time runs across the editor, and the value runs up it.
key a
hold 30
say: Click a key to select it. The bar along the top of the editor now shows its tangent type, with a button for each type.
click $GE_KEY
hold 25
say: Tangents decide how the curve leaves and enters a key. Press T to step through the types: auto, spline, linear, flat and step. This is Blender's interpolation and handle type menus in one key.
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
say: Flat tangents make the hand ease in and ease out, so it slows down gently at each key. That alone makes motion feel far more natural.
command graph_editor.tangent.flat
caption: Right-click > Tangents > Flat
hold 30
say: Drag the end of a handle to shape the curve yourself. Press B to break the handle, so each side moves on its own, and B again to join them.
dragby $GE_HANDLE 0.0 0.08 25
hold 15
key b
hold 15
dragby $GE_HANDLE_MOVED 0.0 0.06 25
hold 15
key b
hold 20
say: Right-click anywhere in the graph editor for the rest: insert or delete keys, buffer curves to compare before and after, and the options. Press G again to close it.
menu $GE_EMPTY
hold 40
key escape
hold 10
key g
hold 20
