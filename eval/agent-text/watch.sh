#!/bin/bash
# start inotify watchers: one per path given; logs to /tmp/eval/logs/<name>.open
for p in "$@"; do
  name=$(basename "$p")
  nohup inotifywait -m -r -q -e open --timefmt '%s' --format '%T %w%f' \
    --exclude '(/build[^/]*(/|$)|/\.git(/|$)|/flatc-src(/|$)|/venv(/|$))' "$p" \
    >> /tmp/eval/logs/$name${TAG:+.$TAG}.open 2>/tmp/eval/logs/$name.err &
done
