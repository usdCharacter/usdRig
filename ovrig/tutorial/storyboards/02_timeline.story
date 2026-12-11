title: Lesson 2: The timeline
blender: Blender's timeline scrubs, plays, sets the start and end frames and moves keyframes.
summary: Scrub, play, jump between keys, set the playback range and move keys in time.
# Setup, not recorded: the course records in one run, so the keys from lesson 1 are still here.
select HandIK
wait 5
rec on
hold 15
say: The timeline is where you control time. Drag along its top row to scrub back and forth and watch the hand move.
drag 0.0075 1.012 0.9925 1.012 60
hold 10
drag 0.9925 1.012 0.3 1.012 40
hold 15
say: Space bar plays and stops, just like in Blender. Home and End jump to the first and last frame of the range.
key space
step 30
key space
hold 10
key end
hold 15
key home
hold 15
say: The comma and full stop keys jump to the previous and next key, which is the quickest way to check your poses.
key .
hold 20
key .
hold 20
key ,
hold 20
say: The bar along the very bottom is the playback range. Drag its right handle in to play only part of the shot, as you would with Blender's end frame field. Drag it back out when you're done.
dragby $RANGE_END -0.25 0.0 30
hold 25
dragby $RANGE_END_IN 0.25 0.0 30
hold 15
say: Keys can move in time, too. Hold Shift and drag in the key lane to select a span of frames.
drag 0.6153 1.0373 0.4057 1.0373 20 shift
hold 20
say: Then drag with the middle mouse button inside that span, and its keys slide along with it. Hold Shift as you start the drag to copy them instead. This is like pressing G or Shift D in Blender's timeline.
drag 0.4895 1.0373 0.5733 1.0373 20 middle
hold 25
say: Changed your mind? Control Z undoes any step, and Control Shift Z redoes it.
key ctrl+z
hold 25
