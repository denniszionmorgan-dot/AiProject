"""Create the reusable background and drone-icon images for the final deck."""
from PIL import Image, ImageDraw

W, H = 1920, 1080
NAVY = (10, 22, 40)
CYAN = (34, 211, 238)
ORANGE = (245, 158, 11)
RING = (18, 43, 67)


def dashed(draw, pts, fill, width=3, dash=14, gap=12):
    """Draw a dashed polyline through pts."""
    carry = 0.0
    on = True
    for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
        dx, dy = x2 - x1, y2 - y1
        seg = (dx * dx + dy * dy) ** .5
        t = 0.0
        while t < seg:
            step = (dash if on else gap) - carry
            if t + step >= seg:
                carry += seg - t
                break
            t += step
            carry = 0.0
            a, b = t / seg, (t + (dash if on else gap)) / seg
            draw.line([(x1 + dx * a, y1 + dy * a), (x1 + dx * min(b, 1), y1 + dy * min(b, 1))],
                      fill=fill, width=width)
            on = not on


def rings(img, center, radii, color=RING, width=2):
    d = ImageDraw.Draw(img)
    cx, cy = center
    for r in radii:
        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=color, width=width)


def drone(size=900):
    img = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    s = size / 900
    centers = [(210, 210), (690, 210), (690, 690), (210, 690)]
    # arms
    for cx, cy in centers:
        d.line([(450 * s, 450 * s), (cx * s, cy * s)], fill=CYAN, width=int(36 * s))
    # rotor rings
    for cx, cy in centers:
        r = 140 * s
        d.ellipse([cx * s - r, cy * s - r, cx * s + r, cy * s + r],
                  outline=CYAN, width=max(3, int(16 * s)))
    # body
    d.rounded_rectangle([362 * s, 362 * s, 538 * s, 538 * s], radius=38 * s, fill=CYAN)
    # center
    r = 30 * s
    d.ellipse([450 * s - r, 450 * s - r, 450 * s + r, 450 * s + r], fill=ORANGE)
    return img


def footer(img, icon):
    d = ImageDraw.Draw(img)
    y = 1012
    d.line([(70, y), (985, y)], fill=CYAN, width=3)
    dashed(d, [(1085, y), (1630, y)], fill=(45, 90, 120), width=3, dash=12, gap=10)
    small = icon.resize((82, 82), Image.LANCZOS)
    img.paste(small, (1020 - 41, y - 41), small)
    ox, oy, r = 1772, y, 21
    d.ellipse([ox - r, oy - r, ox + r, oy + r], outline=ORANGE, width=5)


def content_bg(icon):
    img = Image.new("RGB", (W, H), NAVY)
    rings(img, (1740, -140), [430, 570, 710, 850, 990])
    rings(img, (-100, 1180), [300, 440, 580, 720])
    footer(img, icon)
    return img


def title_bg(icon):
    img = Image.new("RGB", (W, H), NAVY)
    rings(img, (1600, 430), [360, 500, 640, 780, 920])
    rings(img, (80, 1160), [280, 410, 540])
    dashed(ImageDraw.Draw(img), [(120, 982), (380, 950), (690, 900), (980, 835), (1190, 790)],
           fill=(120, 170, 190), width=3, dash=14, gap=13)
    d = ImageDraw.Draw(img)
    d.ellipse([108, 970, 132, 994], fill=ORANGE)
    return img


if __name__ == "__main__":
    icon = drone()
    icon.save("Presentations/drone_icon.png")
    content_bg(icon).save("Presentations/bg_content.png")
    title_bg(icon).save("Presentations/bg_title.png")
    print("theme assets saved")
