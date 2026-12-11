"""Den-Bot dentist service: the inline copy (service code-1 on Den-Bot). Do not edit the service code here.

The Viam inline editor only takes files up to about 32 KB, so this loader runs module/inline_generic_service.py
from github.com/zvallarino/viam-hackathon at the pinned COMMIT. That file is generated from src/models/simjam_test.py
by scripts/make_inline.py. To update code-1: commit and push, then set COMMIT here to the new commit.
"""
import os
import tempfile
import urllib.request

COMMIT = "PINNED_COMMIT"
_URL = f"https://raw.githubusercontent.com/zvallarino/viam-hackathon/{COMMIT}/module/inline_generic_service.py"
_CACHE = os.path.join(tempfile.gettempdir(), f"dentist_service_{COMMIT[:12]}.py")
if not os.path.exists(_CACHE):
    with urllib.request.urlopen(_URL, timeout=60) as _r:
        _src = _r.read().decode("utf-8")
    with open(_CACHE, "w", encoding="utf-8") as _f:
        _f.write(_src)
with open(_CACHE, encoding="utf-8") as _f:
    exec(compile(_f.read(), _CACHE, "exec"))
