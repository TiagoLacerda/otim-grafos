#!/usr/bin/env python3
import binascii
import struct
import sys
import zlib
from pathlib import Path


def chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", binascii.crc32(kind + data))


def convert(source, destination):
    lines = source.read_text().splitlines()
    width = int(lines[2].split()[1])
    height = int(lines[1].split()[1])
    grid = lines[lines.index("map") + 1:]
    if len(grid) != height or any(len(row) != width for row in grid):
        raise ValueError(f"invalid dimensions in {source}")

    pixel = {True: b"\0\0\0\xff", False: b"\0\0\0\0"}
    raw = b"".join(b"\0" + b"".join(pixel[cell in "@OTW"] for cell in row) for row in grid)
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    destination.write_bytes(png)


root = Path(__file__).resolve().parents[1]
source_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "assets/datasets/bgmaps-map"
output_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else source_dir.with_name(source_dir.name.removesuffix("-map") + "-png")
output_dir.mkdir(parents=True, exist_ok=True)
for map_file in sorted(source_dir.glob("*.map")):
    convert(map_file, output_dir / f"{map_file.stem}.png")
print(f"Wrote {len(list(source_dir.glob('*.map')))} PNGs to {output_dir}")
