"""The README as PyPI shows it: its pictures and links into the repository made addresses on GitHub at REF (a tag),
since PyPI has no files beside the README. The README in the repository keeps them relative, to be read offline.

  python tools/readme_for_pypi.py REF    (rewrites README.md in place: run on a checkout made to be packed)
"""
import re
import sys
from pathlib import Path

REPO = "https://github.com/yu-ken0207/site-twin"
ref = sys.argv[1]
readme = Path("README.md")
text = readme.read_text(encoding="utf-8")


def absolute(target: str, picture: bool) -> str:
    if re.match(r"^[a-z]+:|^#|^/", target):
        return target
    return f"{REPO.replace('github.com', 'raw.githubusercontent.com')}/{ref}/{target}" if picture else f"{REPO}/blob/{ref}/{target}"


text = re.sub(r'(<img [^>]*src=")([^"]+)(")', lambda m: m[1] + absolute(m[2], True) + m[3], text)
text = re.sub(r"(!\[[^\]]*\]\()([^)\s]+)(\))", lambda m: m[1] + absolute(m[2], True) + m[3], text)
text = re.sub(r"((?<!!)\[[^\]]*\]\()([^)\s]+)(\))", lambda m: m[1] + absolute(m[2], False) + m[3], text)
readme.write_text(text, encoding="utf-8")
print(f"README.md: pictures and links at {ref}")
