#!/usr/bin/env bash
# Route A: Multiverse Parser (GitHub main, Python 3.10). USD -> MJCF.
#   scripts/route_a_multiverse.sh IN.usda OUT_DIR [extra multiverse_parser args]
# The parser writes mesh files next to the XML, so each run gets its own folder.
set -u
EXP="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
IN="$(realpath "$1")"; OUT="$2"; shift 2
mkdir -p "$OUT"; OUT="$(realpath "$OUT")"
cd "$OUT" || exit 2
# The USD build bundled with the parser links against libpython3.10.so.
LD_LIBRARY_PATH="$EXP/.envs/.python/cpython-3.10-linux-x86_64-gnu/lib" \
  timeout 1800 "$EXP/.envs/multiverse/bin/python" \
  "$EXP/third_party/Multiverse-Parser/scripts/multiverse_parser" \
  --input "$IN" --output "$OUT/workcell.xml" --fixed_base "$@" > "$OUT/convert.log" 2>&1
code=$?
sed -i 's/\x1b\[[0-9;]*m//g' "$OUT/convert.log"
echo "routeA exit=$code $(grep -c 'is not a mesh' "$OUT/convert.log") primitive(s) skipped; log: $OUT/convert.log"
exit $code
