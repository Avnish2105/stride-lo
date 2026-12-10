#!/usr/bin/env bash
# Regenerates the stride_core section of docs/parameters.md from the parameter schema.
# Needs a built stride_core (scripts/build.sh --packages-select stride_core).
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
exe="$root/build/stride_core/stride_params_doc"
doc="$root/docs/parameters.md"
[[ -x "$exe" ]] || { echo "build stride_core first: $exe not found" >&2; exit 1; }
gen="$(mktemp)"
trap 'rm -f "$gen"' EXIT
"$exe" > "$gen"
python3 - "$doc" "$gen" <<'PY'
import sys
doc, gen = sys.argv[1], open(sys.argv[2]).read()
s = open(doc).read()
b, e = "<!-- BEGIN GENERATED -->\n", "<!-- END GENERATED -->"
i, j = s.index(b) + len(b), s.index(e)
open(doc, "w").write(s[:i] + gen + s[j:])
PY
echo "updated $doc"
