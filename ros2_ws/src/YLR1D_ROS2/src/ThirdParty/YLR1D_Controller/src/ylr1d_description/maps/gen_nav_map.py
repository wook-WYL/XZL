#!/usr/bin/env python3
"""Generate nav_test static grid map (aligned with nav_test.world, hand-drawn).

World layout (m, origin = robot spawn):
  room: x in [-6, 6], y in [-4, 4] (four walls)
  obstacles (static): box_a(-3, 1.8, 0.8x0.8) / cyl_b(-2, -2, r0.4) /
                      box_c(2.5, -1.5, 0.7x0.7) / cyl_d(3.5, 1.8, r0.35)
  target: box_target(1.0, 1.0, 0.15) - graspable, NOT an obstacle (excluded)

Grid: 0.05 m/px -> 240 x 160 (x 12m, y 8m).
Free=254(white), occupied=0(black), unknown=205(grey). Walls and obstacles
painted by outline + 1px inflate (approx).
Output: nav_test.pgm + nav_test.yaml (loadable by nav2 map_server).
"""
import math

RES = 0.05
W, H = 240, 160           # 12m x 8m
OX = 120                  # origin x=0 -> col 120 (image x right)
OY = 80                   # origin y=0 -> row 80 (image y up)

FREE, OCC, UNKNOWN = 254, 0, 205
grid = [[FREE] * W for _ in range(H)]


def world_to_px(x, y):
    return int(round(OX + x / RES)), int(round(OY - y / RES))


def fill_rect(x0, y0, x1, y1, val=OCC, pad=0.05):
    px0, py0 = world_to_px(x0 - pad, y0 + pad)
    px1, py1 = world_to_px(x1 + pad, y1 - pad)
    px0, px1 = max(0, min(px0, px1)), min(W - 1, max(px0, px1))
    py0, py1 = max(0, min(py0, py1)), min(H - 1, max(py0, py1))
    for r in range(py0, py1 + 1):
        for cc in range(px0, px1 + 1):
            grid[r][cc] = val


def fill_circle(cx, cy, r, val=OCC, pad=0.05):
    pcx, pcy = world_to_px(cx, cy)
    pr = int(round((r + pad) / RES))
    for rr in range(max(0, pcy - pr), min(H - 1, pcy + pr) + 1):
        for cc in range(max(0, pcx - pr), min(W - 1, pcx + pr) + 1):
            if (cc - pcx) ** 2 + (rr - pcy) ** 2 <= pr * pr:
                grid[rr][cc] = val


# walls (0.2m thick, inflated to grid edge)
fill_rect(-6.1, -4.1, 6.1, -3.9)   # south
fill_rect(-6.1, 3.9, 6.1, 4.1)     # north
fill_rect(-6.1, -4.1, -5.9, 4.1)   # west
fill_rect(5.9, -4.1, 6.1, 4.1)     # east

# obstacles
fill_rect(-3.5, 1.4, -2.5, 2.2)    # box_a (-3, 1.8) 0.8x0.8 rot 0.3 (approx axis-aligned)
fill_circle(-2.0, -2.0, 0.4)       # cyl_b (-2, -2) r0.4
fill_rect(2.1, -1.9, 2.9, -1.1)    # box_c (2.5, -1.5) 0.7x0.7 rot -0.2
fill_circle(3.5, 1.8, 0.35)        # cyl_d (3.5, 1.8) r0.35

with open("maps/nav_test.pgm", "wb") as f:
    f.write(b"P5\n%d %d\n255\n" % (W, H))
    for r in range(H):
        f.write(bytes(grid[r]))

yaml_txt = """image: nav_test.pgm
resolution: 0.05
origin: [-6.0, -4.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
"""
with open("maps/nav_test.yaml", "w") as f:
    f.write(yaml_txt)

print("nav_test.pgm / nav_test.yaml generated (%dx%d @ %.2fm/px)" % (W, H, RES))
