# Cover image for the main page shelf.
#
#   python tools/make_cover.py P2 "Title line 1" "Title line 2" --subtitle "Topic · Method" \
#          --art images/p2/picture.png --out images/covers/p2.png
#
# Without --art it draws a placeholder ("coming soon") cover.

import argparse
from PIL import Image, ImageDraw, ImageFont, ImageOps

W, H, ART_H = 480, 640, 440
DARK = (16, 18, 24)
FONTS = {
    "bold": ["/usr/share/fonts/noto/NotoSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "DejaVuSans-Bold.ttf"],
    "regular": ["/usr/share/fonts/noto/NotoSans-Regular.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "DejaVuSans.ttf"],
}


def font(kind, size):
    for path in FONTS[kind]:
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            pass
    raise SystemExit(f"no {kind} font found, add one to FONTS")


def cover(out, number, title, subtitle, art=None, accent=(0, 200, 120)):
    im = Image.new("RGB", (W, H), DARK)
    d = ImageDraw.Draw(im)
    if art:
        im.paste(ImageOps.fit(Image.open(art).convert("RGB"), (W, ART_H)), (0, 0))
    else:
        for i in range(0, W + ART_H, 28):
            d.line([(i, 0), (i - ART_H, ART_H)], fill=(30, 34, 44), width=10)
        d.text((W / 2, ART_H / 2), "?", font=font("bold", 150), fill=(70, 78, 96), anchor="mm")
    d.rectangle([0, ART_H, W, H], fill=DARK)
    d.rectangle([0, ART_H, W, ART_H + 6], fill=accent)
    d.rounded_rectangle([24, 20, 116, 66], 8, fill=accent)
    d.text((70, 43), number, font=font("bold", 28), fill=(10, 12, 16), anchor="mm")
    y = ART_H + 30
    for line in title:
        d.text((28, y), line, font=font("bold", 38), fill=(240, 242, 246))
        y += 48
    d.text((28, y + 8), subtitle, font=font("regular", 22), fill=(150, 158, 172))
    im.save(out, optimize=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("number", help="badge text, e.g. P2")
    ap.add_argument("title", nargs="+", help="one or two title lines")
    ap.add_argument("--subtitle", default="")
    ap.add_argument("--art", help="picture for the top part; omit for a placeholder cover")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cover(a.out, a.number, a.title, a.subtitle, a.art, (0, 200, 120) if a.art else (110, 120, 140))
    print("saved", a.out)
