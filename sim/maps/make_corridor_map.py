#!/usr/bin/env python3
"""Write sim/maps/corridor.pgm and corridor.yaml for map_server (T1.6b).

Free space is the corridor interior from sim/worlds/corridor.sdf:
x 0..20 m, y -1.5..1.5 m (wall centres at x -0.1, 20.1 and y +-1.6, walls 0.2 m thick).
Everything else is occupied, so the planner never leaves the corridor.
"""
from pathlib import Path

RES = 0.05                     # metres per pixel
X_MIN, X_MAX = -0.5, 20.5      # map extent (m)
Y_MIN, Y_MAX = -2.0, 2.0
FREE_X = (0.0, 20.0)           # corridor interior (m)
FREE_Y = (-1.5, 1.5)

width = round((X_MAX - X_MIN) / RES)
height = round((Y_MAX - Y_MIN) / RES)

pixels = bytearray()
for row in range(height):                  # row 0 is the top of the image (largest y)
    y = Y_MAX - (row + 0.5) * RES          # y at the pixel centre
    for col in range(width):
        x = X_MIN + (col + 0.5) * RES
        free = FREE_X[0] < x < FREE_X[1] and FREE_Y[0] < y < FREE_Y[1]
        pixels.append(254 if free else 0)  # 254 = free (white), 0 = occupied (black)

out = Path(__file__).parent
(out / "corridor.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + bytes(pixels))
(out / "corridor.yaml").write_text(
    "image: corridor.pgm\n"
    "mode: trinary\n"
    f"resolution: {RES}\n"
    f"origin: [{X_MIN}, {Y_MIN}, 0.0]\n"
    "negate: 0\n"
    "occupied_thresh: 0.65\n"
    "free_thresh: 0.25\n"
)
print(f"wrote {width}x{height} map to {out}")
