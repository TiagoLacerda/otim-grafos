#!/usr/bin/env python3
import sys
from pathlib import Path


def convert(source, destination):
    lines = source.read_text().splitlines()
    width = int(lines[2].split()[1])
    height = int(lines[1].split()[1])
    grid = lines[lines.index("map") + 1:]
    if len(grid) != height or any(len(row) != width for row in grid):
        raise ValueError(f"invalid dimensions in {source}")

    runs = []
    for y, row in enumerate(grid):
        x = 0
        while x < width:
            if row[x] not in "@OTW":
                x += 1
                continue
            end = x + 1
            while end < width and row[end] in "@OTW":
                end += 1
            runs.append(f"M{x} {y}h{end - x}v1H{x}z")
            x = end

    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
           f'viewBox="0 0 {width} {height}" shape-rendering="crispEdges">'
           f'<rect width="{width}" height="{height}" fill="#000"/>'
           f'<path d="{"".join(runs)}" fill="#fff"/></svg>\n')
    destination.write_text(svg, encoding="utf-8")


root = Path(__file__).resolve().parents[1]
source_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "assets/datasets/bg512-map"
output_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else source_dir.with_name(source_dir.name.removesuffix("-map") + "-svg")
output_dir.mkdir(parents=True, exist_ok=True)
maps = sorted(source_dir.glob("*.map"))
for map_file in maps:
    convert(map_file, output_dir / f"{map_file.stem}.svg")
print(f"Wrote {len(maps)} SVGs to {output_dir}")
