#!/usr/bin/env python3
"""Assemble day10.asm with the given puzzle input and run it on ucsim s51."""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def write_maps(src: Path, dst: Path) -> None:
    data = src.read_bytes()
    if not data.endswith(b"\n"):
        data += b"\n"
    data += b"\x00"
    lines = []
    for i in range(0, len(data), 16):
        chunk = ", ".join(f"0x{b:02X}" for b in data[i : i + 16])
        lines.append("        .db     " + chunk)
    dst.write_text("\n".join(lines) + "\n")


def halt_addr(lst: Path) -> str:
    lines = lst.read_text().splitlines()
    for i, line in enumerate(lines):
        if re.search(r"\bhalt:", line):
            for follow in lines[i : i + 4]:
                tok = follow.split()
                if tok and re.fullmatch(r"[0-9A-Fa-f]{6}", tok[0]):
                    return tok[0]
    raise SystemExit("halt label not found in listing")


def main() -> None:
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "example.txt"
    write_maps(src, ROOT / "maps.inc")
    subprocess.check_call(["sdas8051", "-l", "-o", "day10.asm"], cwd=ROOT)
    subprocess.check_call(["sdld", "-i", "day10.ihx", "day10.rel"], cwd=ROOT)
    addr = halt_addr(ROOT / "day10.lst")
    uart = ROOT / "uart.txt"
    uart.write_bytes(b"")
    subprocess.check_call(
        [
            "timeout",
            "180",
            "s51",
            "-t",
            "51",
            "-X",
            "11.0592M",
            "-e",
            f"break 0x{addr}",
            "-e",
            "run",
            "-e",
            "quit",
            "-S",
            f"out={uart}",
            str(ROOT / "day10.ihx"),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    sys.stdout.write(uart.read_text())


if __name__ == "__main__":
    main()
