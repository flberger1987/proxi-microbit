"""Include dependency notices and source pointers next to the executable."""

from importlib.metadata import distributions
from pathlib import Path
import sys
import subprocess

out = Path("build/desktop/notices")
out.mkdir(parents=True, exist_ok=True)
lines = [
    f"CPython {sys.version.split()[0]}   https://www.python.org/downloads/source/",
    "Project source and build scripts   https://github.com/flberger1987/proxi-microbit",
]
for pkg in sorted(distributions(), key=lambda d: d.name.lower()):
    if pkg.name.lower() in {"ziglang", "pip", "coverage", "pyserial"}:
        continue
    lines.append(
        f"{pkg.name} {pkg.version}   https://pypi.org/project/{pkg.name}/{pkg.version}/"
    )
    for f in pkg.files or []:
        if not any(s.endswith(".dist-info") for s in f.parts):
            continue
        if not f.name.lower().startswith(
            ("license", "copying", "notice", "copyright", "third_party")
        ):
            continue
        src = Path(pkg.locate_file(f))
        if src.is_file():
            (out / f"{pkg.name}-{f.name}").write_bytes(src.read_bytes())
(out / "Packages.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
(out / "Python-LICENSE.txt").write_text(
    subprocess.check_output([sys.executable, "-c", "print(license)"], text=True),
    encoding="utf-8",
)
for file in (
    Path(sys.base_prefix) / "LICENSE.txt",
    Path(sys.base_prefix) / "lib/python3.12/LICENSE.txt",
):
    if file.exists():
        (out / "Python-LICENSE.txt").write_bytes(file.read_bytes())
        break
