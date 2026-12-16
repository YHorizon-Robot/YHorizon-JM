"""Package the standalone SDK, optionally adding a platform's native libraries."""

import argparse
import hashlib
from pathlib import Path
import shutil
import tempfile
import tomllib


SDK = Path(__file__).resolve().parents[1] / "sdk"
LIBRARIES = {
    "source": (),
    "win64": ("yfoc_motor_sdk.dll", "yfoc_motor_sdk.lib", "libyfoc_motor_sdk.dll.a"),
    "ubuntu24.04-x86_64": ("libyfoc_motor_sdk.so",),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("platform", choices=LIBRARIES)
    parser.add_argument("--lib-dir", type=Path, default=SDK / "lib")
    parser.add_argument("--output", type=Path, default=SDK.parent / "output")
    args = parser.parse_args()

    with (SDK / "src/yfoc-motor-sdk/Cargo.toml").open("rb") as manifest:
        version = tomllib.load(manifest)["package"]["version"]
    name = f"YFOC-Motor-SDK-{version}-{args.platform}"
    args.output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output) as tmp:
        root = Path(tmp) / name
        root.mkdir()
        for filename in ("README.md", "Cargo.toml", "Cargo.lock", "CMakeLists.txt", "build_native.py"):
            shutil.copy2(SDK / filename, root)
        for dirname in ("src", "examples", "include", "python"):
            shutil.copytree(SDK / dirname, root / dirname,
                            ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "target"))
        if LIBRARIES[args.platform]:
            (root / "lib").mkdir()
            for filename in LIBRARIES[args.platform]:
                shutil.copy2(args.lib_dir / filename, root / "lib")
        sums = []
        for path in sorted(root.rglob("*")):
            if path.is_file():
                digest = hashlib.sha256(path.read_bytes()).hexdigest()
                sums.append(f"{digest}  {path.relative_to(root).as_posix()}\n")
        (root / "SHA256SUMS.txt").write_text("".join(sums), encoding="utf-8", newline="\n")
        fmt = "gztar" if args.platform.startswith("ubuntu") else "zip"
        archive = Path(shutil.make_archive(str(root), fmt, tmp, name))
        print(archive.replace(args.output / archive.name))


if __name__ == "__main__":
    main()
