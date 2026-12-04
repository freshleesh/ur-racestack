#!/usr/bin/env bash
# watch.sh <pid> <logfile> <done_regex> [max_s] [max_rss_mb] [idle_s]
# Checks every 10 s, prints NOTHING while healthy. One line on: done, process exit without done,
# log idle > 60 s, timeout, memory over limit (then kills it).
pid=$1; log=$2; re=$3; max=${4:-600}; mem=${5:-8000}; idl=${6:-60}; t0=$(date +%s)
while true; do
  if grep -qE "$re" "$log" 2>/dev/null; then echo "DONE: $(grep -E "$re" "$log" | tail -1 | cut -c1-160)"; exit 0; fi
  if ! kill -0 $pid 2>/dev/null; then sleep 1; grep -qE "$re" "$log" && { echo "DONE: $(grep -E "$re" "$log" | tail -1 | cut -c1-160)"; exit 0; }; echo "DIED: $(tail -2 "$log" | cut -c1-200)"; exit 1; fi
  el=$(( $(date +%s) - t0 )); idle=$(( $(date +%s) - $(stat -c %Y "$log" 2>/dev/null || date +%s) ))
  rss=$(ps -o rss= --ppid $pid -p $pid 2>/dev/null | awk '{s+=$1} END {print int(s/1000)}')
  [ "${rss:-0}" -gt $mem ] && { pkill -P $pid; kill $pid; echo "KILLED: memory ${rss} MB"; exit 1; }
  [ $el -gt $max ] && { echo "TIMEOUT ${el}s: $(tail -1 "$log" | cut -c1-120)"; exit 1; }
  [ $idle -gt $idl ] && [ $(( el % 60 )) -lt 10 ] && echo "IDLE: log quiet ${idle}s (still running)"
  sleep 10
done
