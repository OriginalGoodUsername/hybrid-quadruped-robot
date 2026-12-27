#!/bin/bash
# Simulation checks for spider_walk.ino (Linux, needs g++ and Python 3, takes a few seconds). Usage: ./run.sh
cd "$(dirname "$0")"; B=$(mktemp -d); trap 'rm -rf "$B"' EXIT
python3 - "$B" <<'P'
import re,sys
s=open('../firmware/spider_walk/spider_walk.ino').read()
protos=[m[1]+';' for m in re.finditer(r'^((?:void|bool|int|float) \w+\([^;{]*\))\s*\n?\{',s,re.M) if '(Mode' not in m[1] and 'Body' not in m[1]]
for f in('t','bus','h','car','xw'): open(f'{sys.argv[1]}/{f}.cpp','w').write('#include "stub.h"\n'+'\n'.join(protos)+'\n'+s+open(f'{f}.tail.cpp').read())
P
for f in t bus h car xw; do g++ -std=c++17 -O1 -w -I. "$B/$f.cpp" -o "$B/$f" & done; wait
timeout 70 "$B/t" > "$B/a" & timeout 60 "$B/bus" > "$B/b" & timeout 60 "$B/car" > "$B/c" & timeout 60 "$B/xw" > "$B/d" & wait
[ -n "$KEEP" ] && cp "$B/a" "$KEEP"; grep -hE '^FAIL |XWALK let|GLIDE|CARPOSE|^FIT.*(ok)' "$B/a" "$B/b" "$B/c" "$B/d"; echo "pass $(grep -hc '^PASS' "$B/a") + $(grep -hc '^PASS' "$B/b") + $(grep -hc '^PASS' "$B/c") + $(grep -hc '^PASS' "$B/d")"
for g in 1.2 1.35; do timeout 30 "$B/h" 0 $g | grep RESULT; done
[ "$(grep -hx 'FAILED 0' "$B/a" "$B/b" "$B/c" "$B/d" | wc -l)" = 4 ]
