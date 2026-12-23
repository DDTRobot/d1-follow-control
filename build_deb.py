#!/usr/bin/env python3
"""Build the d1-follow-control Debian package without requiring dpkg-deb."""

import gzip
from datetime import date
import io
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PKG = ROOT / "deb-package"
CONTROL = PKG / "DEBIAN" / "control"


def field(name):
    for line in CONTROL.read_text(encoding="utf-8").splitlines():
        if line.startswith(name + ":"):
            return line.split(":", 1)[1].strip()
    raise ValueError(f"control is missing {name}")


def tar_bytes(base, members, maintainer=False):
    raw = io.BytesIO()
    with tarfile.open(fileobj=raw, mode="w", format=tarfile.GNU_FORMAT) as tar:
        for path in sorted(members, key=lambda p: p.as_posix()):
            arcname = "./" + path.relative_to(base).as_posix()
            info = tar.gettarinfo(str(path), arcname=arcname)
            info.uid = info.gid = 0
            info.uname = info.gname = "root"
            info.mtime = 0
            if info.isfile():
                info.mode = 0o755 if maintainer and path.name != "control" else 0o644
                data = path.read_bytes()
                if maintainer:
                    # dpkg executes these scripts directly. CRLF makes the
                    # shebang resolve to "/bin/bash\r" on Linux (ENOENT).
                    data = data.replace(b"\r\n", b"\n")
                    info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
            else:
                info.mode = 0o755
                tar.addfile(info)
    return gzip.compress(raw.getvalue(), compresslevel=6, mtime=0)


def ar_member(out, name, data):
    header = (
        f"{name:<16}{0:<12}{0:<6}{0:<6}{0o100644:<8o}{len(data):<10}`\n"
    ).encode("ascii")
    if len(header) != 60:
        raise AssertionError("Invalid ar header")
    out.write(header)
    out.write(data)
    if len(data) % 2:
        out.write(b"\n")


def main():
    version = date.today().strftime("%Y.%m.%d")
    control_lines = [
        f"Version: {version}" if line.startswith("Version:") else line
        for line in CONTROL.read_text(encoding="utf-8").splitlines()
    ]
    CONTROL.write_text("\n".join(control_lines) + "\n", encoding="utf-8")

    maintainer_files = [p for p in (PKG / "DEBIAN").rglob("*") if p.is_file()]
    data_files = [p for subdir in ("etc", "opt") for p in (PKG / subdir).rglob("*")]
    control_tar = tar_bytes(PKG / "DEBIAN", maintainer_files, maintainer=True)
    data_tar = tar_bytes(PKG, data_files)

    output = ROOT / f"{field('Package')}_{version}.deb"
    with output.open("wb") as out:
        out.write(b"!<arch>\n")
        ar_member(out, "debian-binary", b"2.0\n")
        ar_member(out, "control.tar.gz", control_tar)
        ar_member(out, "data.tar.gz", data_tar)

    print(f"Build complete: {output}")
    print(f"File size: {output.stat().st_size / 1024 / 1024:.1f} MiB")


if __name__ == "__main__":
    main()
