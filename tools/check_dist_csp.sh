#!/usr/bin/env bash
# The locally generated Trunk module must be allowed by the exact inline
# hash; this is a build-time check, not a runtime JavaScript dependency.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
python3 - <<'PY'
import base64
import hashlib
import re
from pathlib import Path
html = Path("dist/index.html").read_bytes()
policy = re.search(rb'<meta http-equiv="Content-Security-Policy" content="([^"]+)">', html)
assert policy, "missing CSP"
assert b"'unsafe-inline'" not in re.search(rb"script-src [^;]+", policy[1])[0], "unsafe inline scripts"
scripts = re.findall(rb'<script\b(?![^>]*\bsrc=)[^>]*>([\s\S]*?)</script>', html)
assert scripts, "missing inline Trunk bootstrap"
for script in scripts:
    digest = base64.b64encode(hashlib.sha256(script).digest())
    assert b"'sha256-" + digest + b"'" in policy[1], "inline script hash does not match CSP"
print(f"CSP bootstrap check passed ({len(scripts)} inline script(s))")
PY
