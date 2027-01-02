"""Build the embedded ArmDesk Windows icon. Run with Python + numpy + Pillow + PySide6."""
from pathlib import Path
from io import BytesIO
import struct
import numpy as np
from PIL import Image, ImageFilter
from PySide6.QtCore import QByteArray
from PySide6.QtGui import QImage, QPainter
from PySide6.QtSvg import QSvgRenderer


DIR = Path(__file__).resolve().parent
SIZES = (16, 20, 24, 32, 40, 48, 64, 96, 128, 256)
# ArmDesk.html: #brand .mark. Retain exactly the same arm outline as the dashboard.
PATH = 'M3 26h17M6 25l2-6m8 6-2-6m-5-6L6 9a4 4 0 0 1 2-5l10-2a4 4 0 0 1 4 2l3 5-5 3-3-4-5 2 2 3m8 0v4l3 2m0-8 3 2v4'


def symbol(side, size):
    stroke = 2.55 if size <= 20 else 2.33 if size <= 32 else 2.15
    pin = '<circle cx="11" cy="16" r="1" fill="white" stroke="none"/>' if size >= 24 else ''
    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{side}" height="{side}"
        viewBox="0 0 30 30" fill="none" stroke="white" stroke-width="{stroke}"
        stroke-linecap="round" stroke-linejoin="round">
        <path d="{PATH}"/><circle cx="11" cy="16" r="4"/>{pin}
        </svg>"""
    q = QImage(side, side, QImage.Format_RGBA8888)
    q.fill(0)
    svg_renderer = QSvgRenderer(QByteArray(svg.encode('ascii')))
    assert svg_renderer.isValid()
    paint = QPainter(q)
    paint.setRenderHint(QPainter.Antialiasing, True)
    svg_renderer.render(paint)
    paint.end()
    return Image.frombytes("RGBA", (side, side), bytes(q.constBits())).getchannel("A")


def render(size):
    n = max(384, size * 4)
    y, x = (np.mgrid[0:n, 0:n].astype(np.float32) + .5) / n
    # A continuous corner with an inset highlight on the top edge.
    pad = .018 if size <= 32 else .037
    a, b = abs(x - .5), abs(y - .491)
    corner = .304
    inner = .5 - pad - corner
    dx, dy = a - inner, b - inner
    border = corner - (np.maximum(dx, 0)**2.52 + np.maximum(dy, 0)**2.52)**(1/2.52)
    alpha = np.clip(border*n + .5, 0, 1)
    def tone(c): return np.array(c, np.float32)
    def layer(t): return t[..., None]
    blend = np.clip((.36*x + .64*y) * 1.25, 0, 1)
    rgb = tone([77, 184, 255]) + layer(blend) * tone([-77, -84, -4])
    rgb += layer(np.exp(-((x-.30)**2/.26 + (y-.20)**2/.13))) * tone([2, 6, 11])
    rgb += layer(np.clip((y-.7)*3.6, 0, 1)**1.7) * tone([2, -14, -24])
    rgb += layer(np.exp(-((x-.12)**2/.13 + (y-.88)**2/.08))) * tone([-8, 19, 4])
    bevel = np.exp(-((border-.006)/.005)**2)
    rgb += layer(bevel * (1-y)**1.8) * tone([110, 66, 35])
    rgb -= layer(np.exp(-(border/.016)**2) * y) * tone([0, 27, 38])
    rgba = np.concatenate([rgb, layer(alpha*255)], axis=-1)
    body = Image.fromarray(np.uint8(np.clip(rgba, 0, 255)))
    out = Image.new('RGBA', body.size)
    def shadow(mask, offset, softness, opacity, color):
        blur = mask.filter(ImageFilter.GaussianBlur(n*softness))
        shade = Image.new('RGBA', mask.size, color)
        shade.putalpha(blur.point(lambda v: v * opacity))
        out.alpha_composite(shade, (0, round(n*offset)))
    if size >= 40:
        shadow(body.getchannel('A'), .019, .018, .30, '#112955')
    out.alpha_composite(body)
    m = symbol(round(n*(.81 if size <= 20 else .785 if size <= 32 else .748)), size)
    arm = Image.new('L', body.size)
    arm.paste(m, ((n-m.width)//2, (n-m.height)//2+round(n*.009)))
    shadow(arm, .012, .018, .34, '#003ba6')
    out.paste('white', (0, 0, n, n), arm)
    return out.resize((size, size), Image.Resampling.LANCZOS)


def icon_frame(im):
    n = im.width
    if n >= 64:
        buf = BytesIO()
        im.save(buf, format='PNG', optimize=True)
        return buf.getvalue()
    # Legacy icon readers use bottom-up 32-bit DIB with a 1-bit AND mask.
    bmp = im.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    pixels = bmp.tobytes('raw', 'BGRA')
    mask = np.array(bmp.getchannel('A')) == 0
    mask = np.packbits(np.pad(mask, ((0, 0), (0, -n % 32))), axis=1).tobytes()
    return struct.pack('<IiiHHIIiiII', 40, n, 2*n, 1, 32, 0, len(pixels), 0, 0, 0, 0) + pixels + mask


def main():
    images = [render(s) for s in SIZES]
    data = [icon_frame(im) for im in images]
    dest = DIR/'ArmDesk.ico'
    with dest.open('wb') as f:
        f.write(struct.pack('<HHH', 0, 1, len(images)))
        offset = 6 + 16*len(images)
        for n, blob in zip(SIZES, data):
            f.write(struct.pack('<BBBBHHII', n % 256, n % 256, 0, 0, 1, 32, len(blob), offset))
            offset += len(blob)
        f.write(b''.join(data))
    with Image.open(dest) as ico:
        assert ico.ico.sizes() == {(n, n) for n in SIZES}
        for n, im in zip(SIZES, images):
            assert ico.ico.getimage((n, n)).tobytes() == im.tobytes()
    preview = DIR.parent / 'test' / 'icon.png'
    preview.parent.mkdir(exist_ok=True)
    images[-1].save(preview)
    print(dest, dest.stat().st_size, SIZES)


if __name__ == '__main__':
    main()
