#!/usr/bin/env python3
"""Compose docs/readme/img/cover.jpg (the README cover) from one Isaac Sim spectator frame.

The frame is a render of the simulated car standing at its start pose in the base_room scene,
seen by the spectator camera from in front and to its right, with the walls and the floor
darkened. Rendered on linus on 2026-12-10, from the repo root, Isaac only (no stack):

    scripts/sim/sim_isaac.sh isaac --scene base_room \\
      --set scene.spectator.enabled=true \\
      --set "scene.spectator.eye=[2.14, 1.88, 0.28]" --set "scene.spectator.target=[0.86, 3.42, -0.07]" \\
      --set scene.spectator.focal_mm=22 --set scene.spectator.width=1920 --set scene.spectator.height=1080 \\
      --set scene.spectator.jpeg_quality=95 --set scene.spectator.out_dir=output/readme_cover \\
      --set scene.floor.material=glossy_grey --set scene.lighting.shadows=true \\
      --set "scene.materials.glossy_grey.color=[0.05, 0.055, 0.065]" \\
      --set scene.materials.glossy_grey.roughness=0.08 \\
      --set "scene.materials.wall_white.color=[0.13, 0.15, 0.18]"

Frames land in $ISAAC_WS/output/readme_cover/t<sim time>.jpg; any frame after the first second works
(the car does not move). Then:

    python3 docs/readme/make_cover.py $ISAAC_WS/output/readme_cover/t00002.02.jpg

Needs Pillow and the Lato font (apt: fonts-lato).
"""
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent / "img" / "cover.jpg"
TITLE = "f1tenth_more"
SUBTITLE = "Indoor autonomy for a 1/10-scale F1TENTH car on ROS 2 Jazzy"
SHADE = (10, 13, 19)          # colour of the dark band behind the text


def font(style: str, size: int) -> ImageFont.FreeTypeFont:
    path = subprocess.run(["fc-match", "-f", "%{file}", f"Lato:style={style}"],
                          capture_output=True, text=True, check=True).stdout
    return ImageFont.truetype(path, size)


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    im = Image.open(sys.argv[1]).convert("RGB").crop((0, 170, 1920, 970))
    w, h = im.size

    # dark band behind the text: top right, fading out downwards (360 px) and towards the car on the left
    band = Image.new("L", (w // 8, h // 8))
    for y in range(band.height):
        for x in range(band.width):
            fy = max(0.0, 1 - 8 * y / 360)
            fx = min(1.0, max(0.15, (8 * x - 0.30 * w) / (0.30 * w)))
            band.putpixel((x, y), int(175 * fy * fx))
    im = Image.composite(Image.new("RGB", im.size, SHADE), im, band.resize((w, h), Image.BILINEAR))

    # soft vignette on the right and bottom edges
    vig = Image.new("L", (w, h), 0)
    px = vig.load()
    for y in range(h):
        for x in range(0, w, 4):
            dx = max(0.0, (x - 0.55 * w) / (0.45 * w))
            dy = max(0.0, (y - 0.70 * h) / (0.30 * h))
            a = int(min(1.0, (dx * dx + dy * dy) ** 0.5) * 70)
            for k in range(4):
                if x + k < w:
                    px[x + k, y] = a
    im = Image.composite(Image.new("RGB", im.size, SHADE), im, vig)

    ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    x = w - 70
    d.text((x, 36), TITLE, font=font("Black", 124), fill=(255, 255, 255, 255), anchor="ra")
    d.text((x - 2, 192), SUBTITLE, font=font("Regular", 33), fill=(214, 224, 238, 255), anchor="ra")
    im = Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")
    im.save(OUT, quality=88, optimize=True, progressive=True)
    print(f"{OUT}: {OUT.stat().st_size // 1024} KB, {w}x{h}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
