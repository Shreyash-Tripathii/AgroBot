#!/bin/bash
# wait_for.sh <file> <pattern> <timeout_s>   (returns 0 when the pattern appears)
for i in $(seq 1 $(( ${3:-60} / 2 ))); do grep -q -- "$2" "$1" 2>/dev/null && exit 0; sleep 2; done; exit 1
