"""Validate repository-relative pages, anchors and screenshot links without a network."""

from pathlib import Path
import re
from urllib.parse import unquote

root = Path(__file__).resolve().parents[1]
pages = [
    root / "README.md",
    root / "CONTRIBUTING.md",
    root / "LICENSES/README.md",
    *(root / "docs").rglob("*.md"),
]
count = 0
for page in pages:
    for target in re.findall(r"\]\(([^)]+)\)", page.read_text(encoding="utf-8")):
        if "://" in target:
            continue
        name, _, fragment = unquote(target).partition("#")
        dest = (page.parent / name if name else page).resolve()
        if not dest.is_relative_to(root) or not dest.exists():
            raise SystemExit(f"Broken link from {page.name} to {target}")
        if fragment:
            headings = re.findall(r"^#+ +(.+)$", dest.read_text(encoding="utf-8"), re.M)
            anchors = {
                re.sub(r"[^a-z0-9 -]", "", h.lower()).replace(" ", "-")
                for h in headings
            }
            if fragment not in anchors:
                raise SystemExit(f"Missing anchor {target}")
        count += 1
print(f"Verified {count} local documentation links across {len(pages)} files")
