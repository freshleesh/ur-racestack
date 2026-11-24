#!/usr/bin/env python3
"""Derives the dark-background variants of the Unicorn Racing logo for UR Pitwall.

Input (untouched): unicorn_racing_logo.png (navy #001A53 + royal blue #354EA3 on white).
Outputs, next to it:
  logo_dark_full.png    whole lockup, transparent, navy -> white, royal blue -> light blue
  logo_dark_mark.png    the U + unicorn emblem only (header)
  logo_dark_word.png    the UNICORN RACING wordmark only
  app_icon.png          256x256 emblem on a rounded navy tile (window / taskbar icon)
  *.rgba                the mark (96 px high) and the icon (128 px) as raw RGBA with an
                        8-byte header (width, height as u32 LE), embedded by ur-pitwall

The white background is removed by un-mixing every pixel as ink*a + white*(1-a) against
the two brand inks, which keeps the anti-aliased edges clean.
Run: python3 assets/brand/make_variants.py
"""
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
NAVY = (0x00, 0x1A, 0x53)
ROYAL = (0x35, 0x4E, 0xA3)
OUT_NAVY = (255, 255, 255)       # navy parts on dark backgrounds
OUT_ROYAL = (0x8F, 0xA6, 0xFF)   # royal-blue swoosh on dark backgrounds
TILE = (0x00, 0x1A, 0x53)


def unmix(px):
    r, g, b = px[:3]
    best = None
    for ink, out in ((NAVY, OUT_NAVY), (ROYAL, OUT_ROYAL)):
        ar = (255 - r) / max(1, 255 - ink[0])
        ag = (255 - g) / max(1, 255 - ink[1])
        ab = (255 - b) / max(1, 255 - ink[2])
        err = abs(ar - ab) + abs(ag - ab)
        a = max(0.0, min(1.0, (ar + ag + ab) / 3))
        if best is None or err < best[0]:
            best = (err, a, out)
    _, a, out = best
    if a < 0.04:
        return (0, 0, 0, 0)
    return (*out, round(a * 255))


def bbox_rows(img):
    """Row ranges that contain ink."""
    w, h = img.size
    alpha = img.getchannel("A")
    rows = [any(alpha.getpixel((x, y)) > 10 for x in range(0, w, 2)) for y in range(h)]
    spans, start = [], None
    for y, on in enumerate(rows + [False]):
        if on and start is None:
            start = y
        elif not on and start is not None:
            spans.append((start, y))
            start = None
    return spans


def crop(img, y0, y1, pad=6):
    part = img.crop((0, y0, img.width, y1))
    bb = part.getbbox()
    part = part.crop(bb)
    out = Image.new("RGBA", (part.width + 2 * pad, part.height + 2 * pad), (0, 0, 0, 0))
    out.paste(part, (pad, pad))
    return out


def main():
    src = Image.open(HERE / "unicorn_racing_logo.png").convert("RGBA")
    dark = Image.new("RGBA", src.size)
    dark.putdata([unmix(p) for p in src.getdata()])
    full = dark.crop(dark.getbbox())
    full.save(HERE / "logo_dark_full.png")

    # Emblem = the first block of ink rows, wordmark = the rest (separated by a blank gap).
    spans = [s for s in bbox_rows(dark) if s[1] - s[0] > 8]
    mark = crop(dark, spans[0][0], spans[0][1])
    word = crop(dark, spans[1][0], spans[-1][1])
    mark.save(HERE / "logo_dark_mark.png")
    word.save(HERE / "logo_dark_word.png")

    size = 256
    tile = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    ImageDraw.Draw(tile).rounded_rectangle((0, 0, size - 1, size - 1), radius=48, fill=(*TILE, 255))
    m = mark.copy()
    m.thumbnail((int(size * 0.8), int(size * 0.8)), Image.LANCZOS)
    tile.alpha_composite(m, ((size - m.width) // 2, (size - m.height) // 2))
    tile.save(HERE / "app_icon.png")

    def raw(img, path):
        img = img.convert("RGBA")
        with open(path, "wb") as f:
            f.write(img.width.to_bytes(4, "little") + img.height.to_bytes(4, "little"))
            f.write(img.tobytes())

    m96 = mark.copy()
    m96.thumbnail((10_000, 96), Image.LANCZOS)
    raw(m96, HERE / "logo_dark_mark_96.rgba")
    raw(tile.resize((128, 128), Image.LANCZOS), HERE / "app_icon_128.rgba")
    print("mark", mark.size, "word", word.size, "full", full.size)


if __name__ == "__main__":
    main()
