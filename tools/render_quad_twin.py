"""Render the isometric digital-twin image for the QUAD_X4 airframe.

The geometry is the committed Flight model (`config/vehicle_model.yaml`): motor
positions, mass and inertia. The script writes a deterministic RGBA PNG used by
the QGroundControl parameter-center digital-twin panel, so the picture cannot
drift away from the model. Pure standard library (no third-party dependencies).

    python tools/render_quad_twin.py --output ../Flight_GroundControl/resources/qmlimages/Airframe/QuadRotorX_iso.png
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VEHICLE_MODEL = ROOT / "config/vehicle_model.yaml"
DEFAULT_OUTPUT = (
    ROOT.parent / "Flight_GroundControl/resources/qmlimages/Airframe/QuadRotorX_iso.png"
)

# Render at 2x and box-filter down for simple antialiasing.
SUPERSAMPLE = 2
SIZE = 480


def _png_bytes(width: int, height: int, rgba: bytearray) -> bytes:
    raw = bytearray()
    stride = width * 4
    for row in range(height):
        raw.append(0)  # filter type 0
        raw.extend(rgba[row * stride:(row + 1) * stride])

    def chunk(kind: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + kind + payload
                + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF))

    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
            + chunk(b"IDAT", zlib.compress(bytes(raw), 9)) + chunk(b"IEND", b""))


class Canvas:
    def __init__(self, size: int) -> None:
        self.size = size
        self.pixels = bytearray(size * size * 4)

    def blend(self, x: int, y: int, color: tuple[int, int, int], alpha: float) -> None:
        if alpha <= 0.0 or x < 0 or y < 0 or x >= self.size or y >= self.size:
            return
        index = (y * self.size + x) * 4
        a = max(0.0, min(1.0, alpha))
        for channel in range(3):
            src = color[channel] * a
            dst = self.pixels[index + channel] * (1.0 - a)
            self.pixels[index + channel] = int(max(0.0, min(255.0, src + dst)))
        self.pixels[index + 3] = min(255, int(self.pixels[index + 3] + 255 * a))

    def polygon(self, points: list[tuple[float, float]], color: tuple[int, int, int],
                alpha: float = 1.0) -> None:
        if len(points) < 3:
            return
        ys = [p[1] for p in points]
        y_min = max(0, int(math.floor(min(ys))))
        y_max = min(self.size - 1, int(math.ceil(max(ys))))
        edges = []
        n = len(points)
        for i in range(n):
            x1, y1 = points[i]
            x2, y2 = points[(i + 1) % n]
            if y1 != y2:
                edges.append((x1, y1, x2, y2))
        for y in range(y_min, y_max + 1):
            scan = y + 0.5
            crossings = []
            for x1, y1, x2, y2 in edges:
                if (y1 <= scan < y2) or (y2 <= scan < y1):
                    t = (scan - y1) / (y2 - y1)
                    crossings.append(x1 + t * (x2 - x1))
            crossings.sort()
            for i in range(0, len(crossings) - 1, 2):
                x_start = crossings[i]
                x_end = crossings[i + 1]
                for x in range(max(0, int(math.ceil(x_start))), min(self.size - 1, int(math.floor(x_end)))):
                    self.blend(x, y, color, alpha)

    def ellipse(self, cx: float, cy: float, rx: float, ry: float,
                color: tuple[int, int, int], alpha: float = 1.0) -> None:
        y_min = max(0, int(math.floor(cy - ry)))
        y_max = min(self.size - 1, int(math.ceil(cy + ry)))
        for y in range(y_min, y_max + 1):
            dy = (y + 0.5 - cy) / ry if ry else 0.0
            if abs(dy) > 1.0:
                continue
            span = rx * math.sqrt(max(0.0, 1.0 - dy * dy))
            for x in range(max(0, int(math.ceil(cx - span))), min(self.size - 1, int(math.floor(cx + span)))):
                self.blend(x, y, color, alpha)

    def downsample(self, factor: int) -> Canvas:
        size = self.size // factor
        out = Canvas(size)
        for y in range(size):
            for x in range(size):
                r = g = b = a = 0
                for dy in range(factor):
                    for dx in range(factor):
                        index = ((y * factor + dy) * self.size + (x * factor + dx)) * 4
                        r += self.pixels[index]
                        g += self.pixels[index + 1]
                        b += self.pixels[index + 2]
                        a += self.pixels[index + 3]
                count = factor * factor
                index = (y * size + x) * 4
                out.pixels[index] = r // count
                out.pixels[index + 1] = g // count
                out.pixels[index + 2] = b // count
                out.pixels[index + 3] = a // count
        return out


def project(point: tuple[float, float, float], scale: float, center: tuple[float, float]) -> tuple[float, float]:
    """Isometric projection: FRD metres to screen pixels (Y up on screen)."""
    x, y, z = point
    azimuth = math.radians(45.0)
    elevation = math.radians(32.0)
    right = (x * math.cos(azimuth) - y * math.sin(azimuth))
    forward = (x * math.sin(azimuth) + y * math.cos(azimuth))
    screen_x = center[0] + right * scale
    screen_y = center[1] - (forward * math.sin(elevation) - z * math.cos(elevation)) * scale
    return screen_x, screen_y


def depth(point: tuple[float, float, float]) -> float:
    x, y, z = point
    azimuth = math.radians(45.0)
    return -(x * math.sin(azimuth) + y * math.cos(azimuth)) * math.cos(math.radians(32.0)) - z * math.sin(
        math.radians(32.0))


def box_faces(center: tuple[float, float, float], half: tuple[float, float, float]) -> list[list[tuple[float, float, float]]]:
    cx, cy, cz = center
    hx, hy, hz = half
    corners = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                corners.append((cx + sx * hx, cy + sy * hy, cz + sz * hz))
    # Index order matches the sx/sy/sz loop above: bit0=sz sign, bit1=sy sign, bit2=sx sign.
    faces = [
        [0, 1, 3, 2],  # x-
        [4, 6, 7, 5],  # x+
        [0, 4, 5, 1],  # y-
        [2, 3, 7, 6],  # y+
        [0, 2, 6, 4],  # z-
        [1, 5, 7, 3],  # z+
    ]
    return [[corners[i] for i in face] for face in faces]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    arguments = parser.parse_args()

    model = json.loads(VEHICLE_MODEL.read_text(encoding="utf-8"))
    motors = [(float(p[0]), float(p[1]), 0.0) for p in model["motor_position_frd_m"]]
    mass_kg = float(model["mass_kg"])

    size = SIZE * SUPERSAMPLE
    canvas = Canvas(size)
    center = (size / 2.0, size / 2.0)
    scale = size / 1.15  # metres -> pixels; the full X4 span is ~0.72 m diagonal
    body_color = (20, 78, 88)
    arm_color = (32, 152, 162)
    motor_color = (46, 196, 194)
    rotor_color = (120, 240, 235)
    accent = (70, 230, 200)

    # Ground shadow.
    canvas.ellipse(center[0], center[1] + size * 0.24, size * 0.22, size * 0.055,
                   (0, 0, 0), 0.28)

    def arm_prism(start, end, width, thickness):
        direction = (end[0] - start[0], end[1] - start[1])
        length = math.hypot(direction[0], direction[1])
        normal = (-direction[1] / length * width, direction[0] / length * width)
        corners = []
        for point in (start, end):
            for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                corners.append((point[0] + normal[0] * sx, point[1] + normal[1] * sx,
                                 point[2] + thickness * sz * 0.5))
        # Two end caps (0-3, 4-7) and four side faces.
        faces = [[corners[i] for i in (0, 1, 2, 3)], [corners[i] for i in (4, 5, 6, 7)]]
        rings = (corners[0:4], corners[4:8])
        for index in range(4):
            next_index = (index + 1) % 4
            faces.append([rings[0][index], rings[0][next_index], rings[1][next_index], rings[1][index]])
        return faces

    # Arms: oriented prisms from the fuselage to each motor.
    for motor in motors:
        start = (math.copysign(0.035, motor[0]), math.copysign(0.030, motor[1]), -0.010)
        faces = arm_prism(start, (motor[0], motor[1], -0.010), 0.011, 0.010)
        faces.sort(key=lambda face: sum(depth(p) for p in face) / len(face))
        for face in faces:
            points = [project(p, scale, center) for p in face]
            top_face = all(p[2] >= -0.0055 for p in face)
            canvas.polygon(points, (52, 190, 198) if top_face else arm_color, 0.98)
        # Motor cylinder: top disc plus a short body hint.
        top = (motor[0], motor[1], -0.020)
        bottom = (motor[0], motor[1], -0.002)
        top_xy = project(top, scale, center)
        bottom_xy = project(bottom, scale, center)
        radius_px = scale * 0.024
        canvas.ellipse(bottom_xy[0], bottom_xy[1], radius_px, radius_px * 0.62, motor_color, 0.95)
        canvas.polygon([
            (bottom_xy[0] - radius_px, bottom_xy[1]),
            (bottom_xy[0] + radius_px, bottom_xy[1]),
            (top_xy[0] + radius_px, top_xy[1]),
            (top_xy[0] - radius_px, top_xy[1]),
        ], motor_color, 0.95)
        canvas.ellipse(top_xy[0], top_xy[1], radius_px, radius_px * 0.62, (24, 120, 128), 1.0)
        # Rotor disc, translucent, above the motor.
        rotor_xy = project((motor[0], motor[1], -0.030), scale, center)
        rotor_px = scale * 0.095
        canvas.ellipse(rotor_xy[0], rotor_xy[1], rotor_px, rotor_px * 0.62, rotor_color, 0.30)
        canvas.ellipse(rotor_xy[0], rotor_xy[1], rotor_px, rotor_px * 0.62, rotor_color, 0.0)
        # Blade line for readability.
        canvas.polygon([
            (rotor_xy[0] - rotor_px, rotor_xy[1]),
            (rotor_xy[0] - rotor_px * 0.25, rotor_xy[1] - rotor_px * 0.10),
            (rotor_xy[0], rotor_xy[1]),
            (rotor_xy[0] + rotor_px * 0.25, rotor_xy[1] + rotor_px * 0.10),
            (rotor_xy[0] + rotor_px, rotor_xy[1]),
            (rotor_xy[0] + rotor_px * 0.25, rotor_xy[1] - rotor_px * 0.10),
            (rotor_xy[0], rotor_xy[1]),
            (rotor_xy[0] - rotor_px * 0.25, rotor_xy[1] + rotor_px * 0.10),
        ], rotor_color, 0.55)

    # Fuselage: an extruded body box with top highlight and a front marker.
    faces = box_faces((0.0, 0.0, -0.016), (0.075, 0.055, 0.030))
    faces.sort(key=lambda face: sum(depth(p) for p in face) / len(face))
    for face in faces:
        points = [project(p, scale, center) for p in face]
        top_face = all(p[2] <= -0.0305 for p in face)
        canvas.polygon(points, (32, 150, 160) if top_face else body_color, 1.0)
    # Flight-direction marker (nose is -Y in FRD, screen up-right).
    nose = project((0.0, -0.115, -0.046), scale, center)
    left = project((-0.040, -0.058, -0.046), scale, center)
    right = project((0.040, -0.058, -0.046), scale, center)
    canvas.polygon([nose, left, right], accent, 0.95)

    image = canvas.downsample(SUPERSAMPLE)
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_bytes(_png_bytes(image.size, image.size, image.pixels))
    print(f"rendered {arguments.output} from {VEHICLE_MODEL.name} (mass {mass_kg:.2f} kg, "
          f"{len(motors)} motors)")


if __name__ == "__main__":
    main()
