"""Makes docs/run.webp and docs/camera.png: python tools/film.py <path of the film executable>"""
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, BAR, FRAME = 800, 450, 46, 0.16
VIEW, CROP, INSET = (640, 480), (90, 50, 570, 410), (264, 198)
SEED = 22
COLOURS = {"1": "#FFB35C", "2": "#6FE3EA", "3": "#FF9AA2"}
EDGES = [(a, b) for a in range(8) for b in range(a) if bin(a ^ b).count("1") == 1]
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
    size = 3 * W * H + 3 * VIEW[0] * VIEW[1]
    frames = np.frombuffer(run.stdout, np.uint8).reshape(-1, size)
    lines = [line.split("\t") for line in run.stderr.decode().splitlines()]
    events, looks = [e for e in lines if e[1] != "found"], [e for e in lines if e[1] == "found"]
    text, small, images, seen_at, last = font(19), font(13), [], -9.0, 0
    for i, frame in enumerate(frames):
        t = i * FRAME
        image = Image.new("RGB", (W, H + BAR), "#101A26")
        image.paste(Image.fromarray(frame[:3 * W * H].reshape(H, W, 3)), (0, 0))
        view = Image.fromarray(frame[3 * W * H:].reshape(VIEW[1], VIEW[0], 3))
        if int(looks[i][2]) != last:
            last, seen_at = int(looks[i][2]), t
        if t - seen_at < 1.2:                                   # what the latest look has found
            pen = ImageDraw.Draw(view)
            for part in filter(None, looks[i][3].split(";")):
                number, *xy = part.split(" ")
                corner = np.array(xy, float).reshape(8, 2)
                for a, b in EDGES:
                    pen.line([tuple(corner[a]), tuple(corner[b])], COLOURS[number], 4)
        if i == 2:
            view.crop(CROP).resize((960, 720), Image.LANCZOS).save(OUT.with_name("camera.png"))
        image.paste(view.crop(CROP).resize(INSET, Image.LANCZOS), (W - INSET[0] - 12, 12))
        draw = ImageDraw.Draw(image)
        draw.rectangle((W - INSET[0] - 13, 11, W - 12, 12 + INSET[1]), outline="#9DB1C4")
        draw.text((W - INSET[0] - 4, 16), "robot camera", "#EAF2F9", small)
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
