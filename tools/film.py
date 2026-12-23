"""Makes docs/run.webp: python tools/film.py <path of the film executable>"""
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, BAR, FRAME, SEED = 800, 450, 46, 0.16, 43
OUT = Path(__file__).resolve().parents[1] / "docs" / "run.webp"


def font(size):
    for name in ("DejaVuSans.ttf", "LiberationSans-Regular.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def main():
    run = subprocess.run([sys.argv[1], str(SEED), "0.08", str(W), str(H), str(FRAME)], capture_output=True, check=True)
    frames = np.frombuffer(run.stdout, np.uint8).reshape(-1, H, W, 3)
    events = [line.split("\t") for line in run.stderr.decode().splitlines()]
    text, images = font(19), []
    for i, frame in enumerate(frames):
        t = i * FRAME
        image = Image.new("RGB", (W, H + BAR), "#101A26")
        image.paste(Image.fromarray(frame), (0, 0))
        draw = ImageDraw.Draw(image)
        failed = [e for e in events if e[2] == "failed" and 0 <= t - float(e[0]) < 1.6]
        ahead = next((e for e in events if float(e[0]) > t), events[-1])
        if failed:
            draw.rectangle((0, H, 7, H + BAR), fill="#F2A347")
            draw.text((20, H + 12), f"{failed[-1][1]} failed: {failed[-1][3]}", "#F2A347", text)
        else:
            draw.text((20, H + 12), ahead[3] if ahead[1] == "end" else ahead[1], "#EAF2F9", text)
        draw.text((W - 84, H + 12), f"{t:4.1f} s", "#9DB1C4", text)
        images.append(image)
    images[0].save(OUT, save_all=True, append_images=images[1:], quality=60, method=4, loop=0,
                   duration=[80] * (len(images) - 1) + [1800])
    print(OUT.name, len(images), "frames", round(OUT.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
