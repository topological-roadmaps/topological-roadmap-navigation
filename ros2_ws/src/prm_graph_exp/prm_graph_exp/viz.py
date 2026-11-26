"""Gambar peta + roadmap + jalur dengan PIL (tanpa matplotlib/cv2)."""
import numpy as np
from PIL import Image, ImageDraw


def draw_overview(grid, roadmap=None, paths=(), points=(), scale=2, out=None, title=None):
    h, w = grid.data.shape
    img = np.full((h, w, 3), 205, dtype=np.uint8)           # tak diketahui
    img[grid.data == 0] = (255, 255, 255)
    img[(grid.data > 0) & (grid.data < 99)] = (255, 255, 255)
    img[grid.data >= 99] = (20, 20, 20)
    im = Image.fromarray(img[::-1]).resize((w * scale, h * scale), Image.NEAREST)   # baris 0 = bawah -> balik
    d = ImageDraw.Draw(im)

    def px(p):
        c = (p[0] - grid.ox) / grid.res * scale
        r = (h - (p[1] - grid.oy) / grid.res) * scale
        return (float(c), float(r))
    if roadmap is not None:
        for a, b in roadmap.edges:
            d.line([px(roadmap.nodes[a]), px(roadmap.nodes[b])], fill=(90, 140, 230), width=1)
        for p in roadmap.nodes:
            x, y = px(p)
            d.ellipse([x - 2, y - 2, x + 2, y + 2], fill=(220, 50, 50))
    palette = [(0, 160, 60), (230, 130, 0), (150, 40, 190), (0, 150, 200), (200, 0, 120)]
    for i, p in enumerate(paths):
        if p is not None and len(p) > 1:
            d.line([px(q) for q in p], fill=palette[i % len(palette)], width=3)
    for i, (label, p) in enumerate(points):
        x, y = px(p)
        d.ellipse([x - 5, y - 5, x + 5, y + 5], outline=(0, 0, 0), width=2, fill=(255, 220, 0))
        d.text((x + 7, y - 6), label, fill=(0, 0, 0))
    if title:
        d.rectangle([0, 0, im.width, 18], fill=(255, 255, 255))
        d.text((6, 3), title, fill=(0, 0, 0))
    if out:
        im.save(out)
    return im
