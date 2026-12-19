"""A flight CSV from `glidepath --out` to a Rerun recording with its layout."""

import argparse
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

TIMELINE = "time"
KNOT = 0.514444  # m/s
FOOT = 0.3048  # m
DEGREE = np.pi / 180.0

# Palo Alto runway 31, as in fsw/runway.hpp: threshold and far end in degrees.
THRESHOLD = (37.0 + 27.509528 / 60.0, -(122.0 + 6.746287 / 60.0))
FAR_END = (37.0 + 27.825037 / 60.0, -(122.0 + 7.059308 / 60.0))
RUNWAY_WIDTH = 70.0 * FOOT  # FAA airport record for KPAO 13/31
# As in fsw/landing.hpp.
GLIDESLOPE = 3.0 * DEGREE
AIM_POINT = 150.0  # m past the threshold

# WGS 84, as in fsw/geodesy.hpp.
SEMI_MAJOR_AXIS = 6378137.0
ECCENTRICITY_SQUARED = 6.69437999014e-3

PAVEMENT = (150, 150, 160)
MARKING = (235, 235, 235)
GLIDESLOPE_COLOUR = (90, 170, 255)
PATH = (255, 160, 60)
WIND = (110, 220, 130)
AIRFRAME = (225, 225, 235)
TRIM = (200, 60, 60)
WIND_SCALE = 1.5  # m of arrow per m/s
PLOT_WINDOW = 40.0  # s of each plot shown
LINE = rr.Radius.ui_points([1.5])  # the same width at any distance
SEGMENT = 10.0  # m, longest piece of a drawn line

# A Cessna 172 in body axes: x forward, y right, z down, metres from the
# centre of gravity. Fuselage stations front to back: x, half width, top z,
# bottom z.
FUSELAGE = np.array(
    [
        (2.35, 0.12, -0.05, 0.25),
        (1.95, 0.45, -0.32, 0.52),
        (1.15, 0.55, -0.50, 0.62),
        (0.75, 0.57, -0.92, 0.62),
        (-0.90, 0.52, -0.92, 0.55),
        (-2.40, 0.30, -0.42, 0.22),
        (-5.25, 0.05, -0.30, -0.12),
    ]
)
# Flat surfaces: root leading edge, root trailing edge, tip leading edge and
# tip trailing edge, as (x, y, z); each is mirrored about the centerline
# except the fin.
WING = (
    (0.80, 0.0, -0.95),
    (-0.83, 0.0, -0.95),
    (0.55, 5.5, -1.10),
    (-0.58, 5.5, -1.10),
)
TAILPLANE = (
    (-4.35, 0.0, -0.28),
    (-5.35, 0.0, -0.28),
    (-4.65, 1.72, -0.28),
    (-5.35, 1.72, -0.28),
)
FIN = (
    (-4.10, 0.0, -0.35),
    (-5.40, 0.0, -0.35),
    (-5.05, 0.0, -1.85),
    (-5.60, 0.0, -1.85),
)
SURFACE_THICKNESS = 0.10
# Wheel centres on the ground line and their half sizes.
WHEELS = np.array(
    [(1.35, 0.0, 1.10), (-0.45, 1.27, 1.10), (-0.45, -1.27, 1.10)]
)
WHEEL_HALF_SIZE = (0.20, 0.07, 0.22)
GEAR_LEGS = ((1.35, 0.0, 0.50), (-0.30, 0.50, 0.55), (-0.30, -0.50, 0.55))


def quad(a: np.ndarray, b: np.ndarray, c: np.ndarray, d: np.ndarray) -> list:
    return [(a, b, c), (a, c, d)]


def fuselage_triangles() -> list:
    """Eight-sided sections joined station to station, closed at both ends."""
    rings = []
    for x, half, top, bottom in FUSELAGE:
        chamfer = 0.3 * min(half, (bottom - top) / 2.0)
        outline = [
            (half - chamfer, top),
            (half, top + chamfer),
            (half, bottom - chamfer),
            (half - chamfer, bottom),
        ]
        outline += [(-y, z) for y, z in reversed(outline)]
        rings.append(np.array([(x, y, z) for y, z in outline]))
    triangles = []
    for front, back in zip(rings, rings[1:], strict=False):
        for k in range(len(front)):
            n = (k + 1) % len(front)
            triangles += quad(front[k], front[n], back[n], back[k])
    for ring in (rings[0], rings[-1]):
        triangles += [(ring[0], ring[k], ring[k + 1]) for k in range(1, 7)]
    return triangles


def surface_triangles(corners: tuple, across: tuple) -> list:
    """A tapered slab: the four corners pushed half a thickness each way
    along `across`.
    """
    half = 0.5 * SURFACE_THICKNESS * np.asarray(across, dtype=float)
    root_front, root_back, tip_front, tip_back = np.asarray(
        corners, dtype=float
    )
    upper = [
        root_front - half,
        root_back - half,
        tip_back - half,
        tip_front - half,
    ]
    lower = [point + 2.0 * half for point in upper]
    triangles = quad(*upper) + quad(*lower)
    for k in range(4):
        n = (k + 1) % 4
        triangles += quad(upper[k], upper[n], lower[n], lower[k])
    return triangles


def airframe_mesh() -> tuple[np.ndarray, np.ndarray]:
    """Corner positions and their flat-shading normals, three per triangle."""
    mirror = np.array([1.0, -1.0, 1.0])
    triangles = fuselage_triangles() + surface_triangles(FIN, (0, 1, 0))
    for surface in (WING, TAILPLANE):
        side = surface_triangles(surface, (0, 0, 1))
        triangles += side + [tuple(p * mirror for p in t) for t in side]
    for wheel, leg in zip(WHEELS, GEAR_LEGS, strict=True):
        strut = (leg, np.add(leg, (-0.12, 0, 0)), wheel, wheel + (-0.12, 0, 0))
        triangles += surface_triangles(strut, (0, 1, 0))
    corners = np.array(triangles, dtype=np.float32)
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    # Faces are listed in either winding; point every normal away from the
    # airframe's middle so both sides are lit alike.
    outward = corners.mean(axis=1) - corners.reshape(-1, 3).mean(axis=0)
    normals *= np.sign(np.einsum("ij,ij->i", normals, outward))[:, None]
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return corners.reshape(-1, 3), np.repeat(normals, 3, axis=0)


def metres_per_radian(latitude: float) -> np.ndarray:
    """North and east metres per radian of latitude and longitude."""
    w = np.sqrt(1.0 - ECCENTRICITY_SQUARED * np.sin(latitude) ** 2)
    north = SEMI_MAJOR_AXIS * (1.0 - ECCENTRICITY_SQUARED) / w**3
    return np.array([north, SEMI_MAJOR_AXIS / w * np.cos(latitude)])


class RunwayFrame:
    """Metres along the runway from its threshold and left of its centerline."""

    def __init__(self) -> None:
        self.origin = np.radians(THRESHOLD)
        self.scale = metres_per_radian(self.origin[0])
        end = (np.radians(FAR_END) - self.origin) * self.scale
        self.length = float(np.linalg.norm(end))
        self.direction = end / self.length  # unit (north, east)
        self.heading = float(np.arctan2(end[1], end[0]))

    def locate(self, latitude: np.ndarray, longitude: np.ndarray) -> np.ndarray:
        local = (
            np.column_stack([latitude, longitude]) - self.origin
        ) * self.scale
        return self.rotate(local)

    def rotate(self, north_east: np.ndarray) -> np.ndarray:
        """(north, east) to (along, left)."""
        north, east = north_east[:, 0], north_east[:, 1]
        along = north * self.direction[0] + east * self.direction[1]
        right = east * self.direction[0] - north * self.direction[1]
        return np.column_stack([along, -right])


def attitudes(
    roll: np.ndarray, pitch: np.ndarray, yaw: np.ndarray
) -> np.ndarray:
    """Body axes to scene axes (along, left, up), one 3 x 3 per row; yaw is the
    heading right of the runway's.
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    # Runway-aligned north-east-down from body, yaw then pitch then roll.
    down = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    flip = np.diag([1.0, -1.0, -1.0])  # east to left, down to up
    return np.einsum("ij,jkn->nik", flip, down)


def crosswind(run: Path) -> np.ndarray:
    """The wind in scene axes, m/s. The CSV does not carry it, so it is read
    from the scenario in the file's name: autoland_xwind_left_10 is 10 kt
    from the left of the landing direction. Zero for any other name.
    """
    found = re.search(r"xwind_(left|right)_(\d+)", run.stem)
    if found is None:
        return np.zeros(3)
    speed = float(found[2]) * KNOT
    return np.array([0.0, -speed if found[1] == "left" else speed, 0.0])


def log_columns(path: str, times: np.ndarray, columns: object) -> None:
    time = rr.TimeColumn(TIMELINE, duration=times)
    rr.send_columns(path, indexes=[time], columns=columns)


def strip(corners: list) -> np.ndarray:
    """The polyline through corners with a point every SEGMENT metres. One
    long segment passing the camera is drawn far too wide.
    """
    points = [np.asarray(corners[0], dtype=float)]
    for end in np.asarray(corners[1:], dtype=float):
        count = max(1, int(np.ceil(np.linalg.norm(end - points[-1]) / SEGMENT)))
        points += list(np.linspace(points[-1], end, count + 1)[1:])
    return np.array(points)


def log_runway(frame: RunwayFrame, start_along: float) -> None:
    half = RUNWAY_WIDTH / 2.0
    length = frame.length
    edge = [
        [0, -half, 0],
        [length, -half, 0],
        [length, half, 0],
        [0, half, 0],
        [0, -half, 0],
    ]
    rr.log(
        "world/runway/edge",
        rr.LineStrips3D([strip(edge)], colors=[PAVEMENT], radii=LINE),
        static=True,
    )
    dashes = [
        [[x, 0, 0], [x + 30.0, 0, 0]] for x in np.arange(20.0, length - 30, 60)
    ]
    bar = [[[AIM_POINT, -half * 0.6, 0], [AIM_POINT, half * 0.6, 0]]]
    rr.log(
        "world/runway/marks",
        rr.LineStrips3D(dashes + bar, colors=[MARKING], radii=LINE),
        static=True,
    )
    back = AIM_POINT - start_along
    top = [-back + AIM_POINT, 0, back * np.tan(GLIDESLOPE)]
    rr.log(
        "world/glideslope",
        rr.LineStrips3D(
            [strip([[AIM_POINT, 0, 0], top])],
            colors=[GLIDESLOPE_COLOUR],
            radii=LINE,
        ),
        static=True,
    )


def log_aircraft() -> None:
    corners, normals = airframe_mesh()
    rr.log(
        "world/follow/aircraft/airframe",
        rr.Mesh3D(
            vertex_positions=corners,
            vertex_normals=normals,
            albedo_factor=AIRFRAME,
        ),
        static=True,
    )
    rr.log(
        "world/follow/aircraft/wheels",
        rr.Boxes3D(
            centers=WHEELS,
            half_sizes=[WHEEL_HALF_SIZE] * len(WHEELS),
            colors=[TRIM],
            fill_mode="solid",
        ),
        static=True,
    )


def log_flight(
    flight: np.ndarray, frame: RunwayFrame, wind: np.ndarray
) -> None:
    times = flight["time_s"]
    ground = frame.locate(flight["latitude_rad"], flight["longitude_rad"])
    positions = np.column_stack([ground, flight["height_above_ground_m"]])
    log_runway(frame, float(ground[:, 0].min()))
    log_aircraft()
    log_columns(
        "world/follow", times, rr.Transform3D.columns(translation=positions)
    )
    yaw = flight["heading_rad"] - frame.heading
    turns = attitudes(flight["roll_rad"], flight["pitch_rad"], yaw)
    log_columns(
        "world/follow/aircraft",
        times,
        rr.Transform3D.columns(mat3x3=turns.reshape(-1, 9)),
    )
    knots = float(np.linalg.norm(wind)) / KNOT
    if knots > 0.5:
        rr.log(
            "world/follow/wind",
            rr.Arrows3D(
                origins=[-WIND_SCALE * wind + [0, 0, 4.0]],
                vectors=[WIND_SCALE * wind],
                colors=[WIND],
                radii=[0.15],
                labels=[f"wind {knots:.0f} kt"],
            ),
            static=True,
        )
    # One piece of path per cycle; the view shows every piece up to the cursor.
    rr.log(
        "world/path",
        rr.LineStrips3D.from_fields(colors=[PATH], radii=LINE),
        static=True,
    )
    pieces = np.stack([positions[:-1], positions[1:]], axis=1)
    log_columns("world/path", times[1:], rr.LineStrips3D.columns(strips=pieces))
    log_plots(flight, times, ground)


def log_plots(
    flight: np.ndarray, times: np.ndarray, ground: np.ndarray
) -> None:
    series = {
        "height/aircraft": flight["height_above_ground_m"],
        "speed/airspeed": flight["calibrated_airspeed_m_s"] / KNOT,
        "speed/target": flight["target_calibrated_airspeed_m_s"] / KNOT,
        "centerline/aircraft": -ground[:, 1],
    }
    for path, values in series.items():
        rr.log(path, rr.SeriesLines(names=path.split("/")[1]), static=True)
        log_columns(path, times, rr.Scalars.columns(scalars=values))


def blueprint() -> rrb.Blueprint:
    # Seen from the aircraft's position, so the camera flies with it.
    scene = rrb.Spatial3DView(
        origin="/world/follow",
        contents="/world/**",
        name="aircraft, flown path (orange) and glideslope (blue)",
        eye_controls=rrb.EyeControls3D(
            position=[-34.0, 13.0, 9.0],
            look_target=[6.0, 0.0, -1.0],
            eye_up=[0, 0, 1],
        ),
        line_grid=rrb.LineGrid3D(spacing=25.0),
        time_ranges=rrb.VisibleTimeRange(
            TIMELINE,
            start=rrb.TimeRangeBoundary.infinite(),
            end=rrb.TimeRangeBoundary.cursor_relative(),
        ),
    )
    edge = rrb.TimeRangeBoundary.cursor_relative
    window = rrb.VisibleTimeRange(
        TIMELINE, start=edge(seconds=-PLOT_WINDOW), end=edge()
    )
    plots = rrb.Vertical(
        rrb.TimeSeriesView(
            origin="/height", name="height above ground, m", time_ranges=window
        ),
        rrb.TimeSeriesView(
            origin="/speed", name="airspeed, kt", time_ranges=window
        ),
        rrb.TimeSeriesView(
            origin="/centerline",
            name="right of the centerline, m",
            time_ranges=window,
        ),
    )
    return rrb.Blueprint(
        rrb.Horizontal(scene, plots, column_shares=[68, 32]),
        rrb.TimePanel(state="collapsed", timeline=TIMELINE, loop_mode="all"),
        collapse_panels=True,
    )


def convert(run: Path, out: Path) -> None:
    flight = np.genfromtxt(run, delimiter=",", names=True)
    if flight.size == 0:
        msg = f"{run} has no rows"
        raise ValueError(msg)
    rr.init("glidepath", strict=True)
    rr.save(out, default_blueprint=blueprint())
    log_flight(np.atleast_1d(flight), RunwayFrame(), crosswind(run))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="CSV from glidepath --out")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    out = args.run.with_suffix(".rrd")
    convert(args.run, out)
    print(out)
    if not args.no_open:
        subprocess.run([sys.executable, "-m", "rerun", out], check=True)


if __name__ == "__main__":
    main()
