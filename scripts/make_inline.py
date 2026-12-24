#!/usr/bin/env python3
"""Generate the inline-module variant (service code-1 on Den-Bot) from src/models/simjam_test.py.

The inline module must keep its platform class name and MODEL, and its venv has no Pillow (installed on first use).
Writes module/inline_generic_service.py. Push it with the Viam MCP edit_inline_module_code (see scripts/inline_edits.py).
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
INLINE_FAMILY = 'ModelFamily("hackathons", "37368773-fbd4-4bb9-b684-a4197be32ede"), "generic-service"'

s = (ROOT / "src/models/simjam_test.py").read_text(encoding="utf-8")
s = s.replace("class SimJamTest(Generic, EasyResource):", "class GenericService(Generic, EasyResource):", 1)
s = s.replace('ModelFamily("hackathons", "dentist-bot"), "simjam-test"', INLINE_FAMILY, 1)
old = '''    import io
    from PIL import Image
    return'''
new = '''    import io
    try:
        from PIL import Image
    except ImportError:  # the inline module's venv has no Pillow and no pip: install it with uv on first use
        import glob, importlib, shutil, subprocess, sys
        uv = shutil.which("uv") or next(iter(glob.glob("/root/.viam/**/bin/uv", recursive=True)), None)
        if uv:
            subprocess.run([uv, "pip", "install", "--python", sys.executable, "pillow"], check=False, timeout=300)
        importlib.invalidate_caches()
        from PIL import Image
    return'''
assert old in s and "class GenericService" in s and INLINE_FAMILY in s
s = s.replace(old, new, 1)
(ROOT / "module/inline_generic_service.py").write_text(s, encoding="utf-8", newline="\n")
print("module/inline_generic_service.py", len(s.splitlines()), "lines")

# The Viam inline editor (and the MCP read/update tools) only handle files up to about 32 KB, and this file is bigger.
# So code-1 runs module/inline_loader.py, which downloads this generated file from GitHub at a pinned commit.
# To update code-1: commit + push, then set COMMIT in code-1's loader to the new commit (one-line edit).
