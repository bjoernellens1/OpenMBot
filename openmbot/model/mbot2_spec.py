"""The one mBot2 robot model description: kinematic tree, named frames, materials and part geometry.

Every derived format (GLB/DAE meshes, URDF, simple URDF, frames.json) is generated from this
module by scripts/gen_robot_model.py, and the simulator, mapper and ROS twin import their
kinematic constants from here. Plain Python, no dependencies.

Axes: X forward, Y left, Z up, metres, radians. base_footprint is on the ground; base_link is the
axle centre (the mesh origin). Joint origins are given in the parent frame, rpy is ROS fixed-axis
roll-pitch-yaw.
"""
import math
from dataclasses import dataclass, field

# ------------------------------------------------------------------ kinematics
WHEEL_RADIUS_M = 0.0319
WHEEL_WIDTH_M = 0.0168
HALF_TRACK_M = 0.053            # wheel centre to the centreline
WHEEL_TRACK_M = 2 * HALF_TRACK_M
WHEEL_MASS_KG = 0.03
# Nominal kinematics of the simulator, the dead-reckoning Calibration defaults and the firmware
# virtual robot. They predate the CAD-derived geometry above and differ from it (track 7 %, radius
# 8 %); many encoder-count fixtures encode them, so they stay until the bench wheel calibration
# decides one value. Kept here so the gap is one visible, tested place.
NOMINAL_WHEEL_TRACK_M = 0.12
NOMINAL_WHEEL_RADIUS_M = 0.03
BODY_MASS_KG = 0.4
BODY_BOX_M = (0.175, 0.127, 0.094)  # collision box and inertia estimate: measured overall size incl. wheels
BODY_BOX_CENTER_M = (0.0225, 0.0, 0.0151)  # measured x -0.065..0.110; z 0..0.094 above ground (base_link at 0.0319)
BODY_RADIUS_M = 0.08            # footprint circle the simulator uses for wall contact
CASTER_RADIUS_M = 0.008
CASTER_MASS_KG = 0.01
CASTER_X_M = 0.063              # ball caster under the FRONT, ahead of the axle
SONAR_MAX_RANGE_M = 3.0

# ----------------------------------------------------- CyberPi layout (base_link, metres)
PLATE_Z0, PLATE_Z1 = -0.0125, -0.0090      # anodised chassis plate
BOX_TOP_Z = PLATE_Z1 + 0.0595              # shield/shell top = CyberPi board bottom (CyberPi top 92 mm above ground, measured)
BOARD_TOP_Z = BOX_TOP_Z + 0.0095           # CyberPi board top surface
SCREEN_X = 0.010                           # screen centre
SCREEN_SIZE_M = 0.030                      # square 1.44 inch panel, visible area
SCREEN_PX = 128
SCREEN_Z = BOARD_TOP_Z + 0.0015            # emissive surface height
LED_X = -0.0425
LED_Y = tuple(-0.0136 + k * 0.0068 for k in range(5))
LED_NAMES = ("led_red", "led_orange", "led_green", "led_cyan", "led_purple")
LED_COLORS = ((1.0, 0.1, 0.1), (1.0, 0.5, 0.1), (0.1, 1.0, 0.3), (0.1, 0.9, 1.0), (0.7, 0.2, 1.0))
JOY_X = -0.0345
SPEAKER_XY = (SCREEN_X, -0.0225)           # estimated; grille on the board top

# ------------------------------------------------- ultrasonic module (front) and eyes
SONAR_X = 0.0900                           # housing centre plane (measured)
SONAR_FACE_X = SONAR_X + 0.0035            # housing front face (eye LEDs sit here)
SONAR_TUBE_FRONT_X = SONAR_X + 0.0165      # transducer mesh face (measured front at 0.1065)
SONAR_EYE_Y = 0.0170                       # transducer centre offset from the centreline
SONAR_EYE_Z = 0.0240                       # eye centres ~56 mm above ground (measured)
EYE_RING_R = 0.0125
# Segment order matches firmware/core/lights.py EYE_SEGMENTS: 0-3 the robot's right eye, 4-7 the
# left; per eye clockwise seen from the front starting at the upper-left quarter.
_EYE_QUARTERS = ((-1, 1), (1, 1), (1, -1), (-1, -1))  # (viewer-right sign, up sign)

# ----------------------------------------------------------- quad colour sensor
QUAD_X, QUAD_Z = 0.0820, -0.0165           # board centre (measured)
QUAD_SPOT_Y = tuple(-0.0225 + k * 0.0150 for k in range(4))
QUAD_SPOT_Z = QUAD_Z - 0.0020 - 0.0006     # underside of the sensor patches


@dataclass(frozen=True)
class Frame:
    """A link and the joint attaching it to its parent."""

    name: str
    xyz: tuple
    rpy: tuple = (0.0, 0.0, 0.0)
    parent: str = "base_link"
    joint_type: str = "fixed"          # fixed or continuous (axis +Y)
    kind: str = "frame"
    meta: dict = field(default_factory=dict, compare=False)

    @property
    def joint_name(self):
        return (self.name[:-5] if self.name.endswith("_link") else self.name) + "_joint"


def _eye_frames():
    frames = []
    for eye, side in (("right", -1), ("left", 1)):
        for q, (sx, sz) in enumerate(_EYE_QUARTERS):
            # seen from the front (+X points at the viewer) viewer-left is the robot's right (-Y)
            dy = sx * EYE_RING_R * math.sqrt(0.5)
            dz = sz * EYE_RING_R * math.sqrt(0.5)
            index = q + (0 if side == -1 else 4)
            frames.append(Frame(
                f"sonar_eye_{index}", (SONAR_FACE_X, side * SONAR_EYE_Y + dy, SONAR_EYE_Z + dz),
                kind="eye", meta={"index": index, "eye": eye, "quarter": q}))
    return frames


def _build_frames():
    flip = (math.pi, 0.0, 0.0)  # z down: the colour sensors look at the floor
    f = [
        Frame("base_footprint", (0.0, 0.0, 0.0), parent="", kind="root"),
        Frame("base_link", (0.0, 0.0, WHEEL_RADIUS_M), parent="base_footprint", kind="body"),
        Frame("left_wheel", (0.0, HALF_TRACK_M, 0.0), joint_type="continuous", kind="wheel"),
        Frame("right_wheel", (0.0, -HALF_TRACK_M, 0.0), joint_type="continuous", kind="wheel"),
        Frame("caster_link", (CASTER_X_M, 0.0, CASTER_RADIUS_M - WHEEL_RADIUS_M), kind="caster"),
        Frame("sonar_link", (SONAR_TUBE_FRONT_X, 0.0, SONAR_EYE_Z), kind="sonar"),  # midpoint of the two transducers
        Frame("imu_link", (0.0, 0.0, 0.02), kind="imu"),
        Frame("sonar_left", (SONAR_TUBE_FRONT_X, SONAR_EYE_Y, SONAR_EYE_Z), kind="transducer"),
        Frame("sonar_right", (SONAR_TUBE_FRONT_X, -SONAR_EYE_Y, SONAR_EYE_Z), kind="transducer"),
    ]
    f += _eye_frames()
    f.append(Frame(
        "cyberpi_screen", (SCREEN_X, 0.0, SCREEN_Z), (0.0, 0.0, -math.pi / 2), kind="screen",
        meta={"width_px": SCREEN_PX, "height_px": SCREEN_PX,
              "size_m": [SCREEN_SIZE_M, SCREEN_SIZE_M],
              "pixel_pitch_m": SCREEN_SIZE_M / SCREEN_PX,
              "origin": "centre of the visible area, on the emissive surface",
              "x_axis": "screen right (robot -Y); the viewer stands behind the robot",
              "y_axis": "screen up (robot +X)", "z_axis": "out of the screen (up)",
              "pixel_to_frame": "x = (col + 0.5 - w/2) * pitch, y = (h/2 - row - 0.5) * pitch"}))
    for k in range(5):
        f.append(Frame(f"cyberpi_led_{k}", (LED_X, LED_Y[k], BOARD_TOP_Z), kind="led",
                       meta={"index": k, "color": list(LED_COLORS[k]),
                             "material": LED_NAMES[k]}))
    f.append(Frame("cyberpi_speaker", (SPEAKER_XY[0], SPEAKER_XY[1], BOARD_TOP_Z), kind="speaker",
                   meta={"estimated": True}))
    f.append(Frame("quad_color_link", (QUAD_X, 0.0, QUAD_SPOT_Z), flip, kind="color_sensor"))
    for k in range(4):
        f.append(Frame(f"quad_spot_{k}", (QUAD_X, QUAD_SPOT_Y[k], QUAD_SPOT_Z), flip,
                       kind="color_spot", meta={"index": k}))
    return f


FRAMES = _build_frames()
FRAME = {fr.name: fr for fr in FRAMES}

# Primitive collision / simple-visual shapes (link name -> shape). Cylinders lie along Y.
COLLISIONS = {
    "base_link": {"shape": "box", "size": BODY_BOX_M, "xyz": BODY_BOX_CENTER_M, "rpy": (0, 0, 0)},
    "left_wheel": {"shape": "cylinder", "radius": WHEEL_RADIUS_M, "length": WHEEL_WIDTH_M,
                   "xyz": (0, 0, 0), "rpy": (math.pi / 2, 0, 0)},
    "right_wheel": {"shape": "cylinder", "radius": WHEEL_RADIUS_M, "length": WHEEL_WIDTH_M,
                    "xyz": (0, 0, 0), "rpy": (math.pi / 2, 0, 0)},
    "caster_link": {"shape": "sphere", "radius": CASTER_RADIUS_M, "xyz": (0, 0, 0), "rpy": (0, 0, 0)},
}
# Extra primitive-only visual for the simple URDF (the mesh variant draws the sonar in the mesh).
SIMPLE_VISUALS = {"sonar_link": {"shape": "box", "size": (0.02, 0.04, 0.02), "material": "sensor"}}
SIMPLE_MATERIALS = {"body": (0.15, 0.45, 0.85, 1), "tyre": (0.1, 0.1, 0.1, 1),
                    "sensor": (0.9, 0.6, 0.1, 1)}
SIMPLE_COLOR = {"base_link": "body", "left_wheel": "tyre", "right_wheel": "tyre",
                "caster_link": "tyre", "sonar_link": "sensor"}
INERTIALS = {  # link -> (mass, centre)
    "base_link": (BODY_MASS_KG, BODY_BOX_CENTER_M),
    "left_wheel": (WHEEL_MASS_KG, (0, 0, 0)),
    "right_wheel": (WHEEL_MASS_KG, (0, 0, 0)),
    "caster_link": (CASTER_MASS_KG, (0, 0, 0)),
}

# Mesh files (package://openmbot_ros/meshes/<name>) per link, attached at the link origin.
MESH_BASENAMES = {"base_link": "mbot2_body", "left_wheel": "mbot2_wheel", "right_wheel": "mbot2_wheel"}

# --------------------------------------------------------------------- materials
MATERIALS = {
    "alu_blue": dict(color=(0.0, 0.35, 0.68), metallic=0.6, rough=0.3),   # bright anodised blue, sRGB ~(0,159,215)
    "alu_edge": dict(color=(0.10, 0.38, 0.88), metallic=0.7, rough=0.28),
    "plastic": dict(color=(0.045, 0.05, 0.06), metallic=0.0, rough=0.5),
    "shell_smoke": dict(color=(0.55, 0.62, 0.66), metallic=0.0, rough=0.08, alpha=0.32),  # smoked clear shell
    "pcb": dict(color=(0.03, 0.034, 0.042), metallic=0.1, rough=0.38),
    "rubber": dict(color=(0.025, 0.025, 0.028), metallic=0.0, rough=0.92),
    "hub": dict(color=(0.03, 0.03, 0.035), metallic=0.0, rough=0.55),      # black wheel hub (photos)
    "steel": dict(color=(0.78, 0.8, 0.83), metallic=1.0, rough=0.28),
    "mesh": dict(color=(0.08, 0.085, 0.09), metallic=0.8, rough=0.55),
    "sonar_pcb": dict(color=(0.1, 0.34, 0.8), metallic=0.1, rough=0.45),
    "white": dict(color=(0.9, 0.92, 0.95), metallic=0.0, rough=0.45),
    "hole": dict(color=(0.01, 0.012, 0.015), metallic=0.0, rough=0.8),
    "screen_bg": dict(color=(0.01, 0.02, 0.035), metallic=0.0, rough=0.2,
                      emissive=(0.02, 0.1, 0.2)),
    "screen_ui": dict(color=(0.1, 0.5, 0.8), metallic=0.0, rough=0.2, emissive=(0.25, 0.85, 1.0)),
    "screen_ui2": dict(color=(0.9, 0.55, 0.1), metallic=0.0, rough=0.2, emissive=(1.0, 0.65, 0.15)),
    "eye_led": dict(color=(0.55, 0.75, 1.0), metallic=0.0, rough=0.3, emissive=(0.15, 0.3, 0.6)),
    "button": dict(color=(0.75, 0.78, 0.82), metallic=0.3, rough=0.4),
}
for _n, _c in zip(LED_NAMES, LED_COLORS):
    MATERIALS[_n] = dict(color=_c, metallic=0.0, rough=0.3, emissive=_c)


# ------------------------------------------------------------------ part geometry
# A part is (material, kind, params). Kinds (builders live in scripts/gen_robot_model.py):
#   rbox(size, radius, center, n)   prism_rrect(x0, x1, y0, y1, r, arc, z0, z1)
#   cyl(radius, length, segs, bevel, center, axis)   ring(r, center, axis, segs)
#   dome(radius, center, axis, segs)       axis is the cylinder / dome axis: x, y or z
def _p(material, kind, **params):
    return (material, kind, params)


def _wheel_dims():
    return {"radius": WHEEL_RADIUS_M, "width": WHEEL_WIDTH_M, "bore_r": 0.0215, "lugs": 30,
            "tread_depth": 0.0014}


WHEEL = _wheel_dims()


def body_parts():
    P = []
    z0, z1, zb, zt = PLATE_Z0, PLATE_Z1, BOX_TOP_Z, BOARD_TOP_Z
    # anodised chassis plate with bent side rails, slots and mounting holes
    P.append(_p("alu_blue", "prism_rrect", x0=-0.065, x1=0.110, y0=-0.046, y1=0.046, r=0.014,
                arc=6, z0=z0, z1=z1))
    for sx in (-0.062, -0.02, 0.022):
        for sy in (-0.032, 0.032):
            P.append(_p("hole", "prism_rrect", x0=sx - 0.0095, x1=sx + 0.0095, y0=sy - 0.0045,
                        y1=sy + 0.0045, r=0.0044, arc=4, z0=z1, z1=z1 + 0.0003))
    for hx in (-0.078, -0.052, 0.052, 0.078):
        for hy in (-0.016, 0.016):
            P.append(_p("hole", "cyl", radius=0.0034, length=0.0003, segs=20, bevel=0,
                        center=(hx, hy, z1 + 0.00015), axis="z"))
    for side in (-1, 1):
        P.append(_p("alu_edge", "rbox", size=(0.175, 0.0032, 0.0300), radius=0.0014,
                    center=(0.0225, side * 0.0445, z0 + 0.0150), n=2))
    P.append(_p("alu_edge", "rbox", size=(0.0032, 0.083, 0.014), radius=0.0012,
                center=(-0.0635, 0, z0 + 0.0070), n=2))
    P.append(_p("alu_edge", "rbox", size=(0.0032, 0.083, 0.010), radius=0.0012,
                center=(0.1085, 0, z0 + 0.0050), n=2))
    # motors / gearboxes between rails and wheels
    for side in (-1, 1):
        P.append(_p("plastic", "cyl", radius=0.0125, length=0.020, segs=32, bevel=0.0012,
                    center=(0, side * 0.0385, 0), axis="y"))
        P.append(_p("steel", "cyl", radius=0.0045, length=0.0045, segs=24, bevel=0,
                    center=(0, side * 0.0470, 0), axis="y"))
        P.append(_p("steel", "cyl", radius=0.0030, length=0.006, segs=24, bevel=0,
                    center=(0, side * 0.0488, 0), axis="y"))
        P.append(_p("alu_edge", "rbox", size=(0.020, 0.004, 0.012), radius=0.0012,
                    center=(0, side * 0.0390, -0.0055), n=2))
    # battery / shield box with vent ribs and a terminal block
    P.append(_p("plastic", "rbox", size=(0.108, 0.084, 0.0595), radius=0.0035,
                center=(0.025, 0, z1 + 0.02975), n=3))
    # smoked transparent shell over the shield (measured x -0.029..+0.079, y ±0.042, 50-88 mm above ground)
    P.append(_p("shell_smoke", "rbox", size=(0.110, 0.086, 0.040), radius=0.006,
                center=(0.025, 0, 0.0371), n=3))
    for k in range(7):
        for side in (-1, 1):
            P.append(_p("pcb", "rbox", size=(0.0045, 0.0010, 0.016), radius=0.0004,
                        center=(-0.040 + k * 0.0085, side * 0.0332, 0.0060), n=1))
    P.append(_p("pcb", "rbox", size=(0.012, 0.030, 0.010), radius=0.0015,
                center=(-0.058, 0, 0.0035), n=2))
    # CyberPi controller: board, bezel, square 128x128 screen with a stylised UI
    P.append(_p("pcb", "rbox", size=(0.084, 0.058, 0.0095), radius=0.0030,
                center=(-0.004, 0, zb + 0.00475), n=3))
    P.append(_p("plastic", "rbox", size=(0.0375, 0.0345, 0.0016), radius=0.0020,
                center=(SCREEN_X, 0, zt + 0.0004), n=2))
    h = SCREEN_SIZE_M / 2
    sx0, sx1 = SCREEN_X - h, SCREEN_X + h
    P.append(_p("screen_bg", "prism_rrect", x0=sx0, x1=sx1, y0=-h, y1=h, r=0.0018, arc=4,
                z0=zt + 0.0012, z1=zt + 0.0015))
    P.append(_p("screen_ui", "prism_rrect", x0=sx0 + 0.0015, x1=sx1 - 0.0015, y0=0.0100, y1=0.0128,
                r=0.0008, arc=2, z0=zt + 0.0015, z1=zt + 0.0018))
    for k, hgt in enumerate((0.006, 0.010, 0.0075, 0.013, 0.009, 0.0115)):
        bx = sx0 + 0.0020 + k * 0.0042
        P.append(_p("screen_ui", "prism_rrect", x0=bx, x1=bx + 0.0030, y0=-0.0125,
                    y1=-0.0125 + hgt, r=0.0006, arc=2, z0=zt + 0.0015, z1=zt + 0.0018))
    P.append(_p("screen_ui2", "prism_rrect", x0=sx1 - 0.0070, x1=sx1 - 0.0030, y0=0.0040,
                y1=0.0080, r=0.0019, arc=6, z0=zt + 0.0015, z1=zt + 0.0018))
    # joystick and four buttons
    P.append(_p("steel", "cyl", radius=0.0070, length=0.0016, segs=28, bevel=0,
                center=(JOY_X, 0, zt + 0.0008), axis="z"))
    P.append(_p("plastic", "cyl", radius=0.0026, length=0.0045, segs=20, bevel=0.0008,
                center=(JOY_X, 0, zt + 0.0038), axis="z"))
    P.append(_p("button", "cyl", radius=0.0050, length=0.0016, segs=24, bevel=0,
                center=(JOY_X, 0, zt + 0.0062), axis="z"))
    for by in (-0.0185, 0.0185):
        P.append(_p("button", "cyl", radius=0.0042, length=0.0026, segs=24, bevel=0.0006,
                    center=(JOY_X, by, zt + 0.0013), axis="z"))
    for by in (-0.0235, 0.0235):
        P.append(_p("button", "cyl", radius=0.0033, length=0.0022, segs=24, bevel=0.0006,
                    center=(-0.0200, by, zt + 0.0011), axis="z"))
    # five RGB LED domes along the rear edge, at their frames
    for k, key in enumerate(LED_NAMES):
        P.append(_p(key, "dome", radius=0.0030, center=(LED_X, LED_Y[k], zt), axis="z", segs=20))
    # speaker grille
    P.append(_p("hole", "cyl", radius=0.0040, length=0.0006, segs=24, bevel=0,
                center=(SPEAKER_XY[0], SPEAKER_XY[1], zt + 0.0003), axis="z"))
    for rr in (0.0015, 0.0028):
        P.append(_p("steel", "ring", r=rr, center=(SPEAKER_XY[0], SPEAKER_XY[1], zt + 0.0006),
                    axis="z", segs=24))
    P.append(_p("steel", "rbox", size=(0.0034, 0.0090, 0.0036), radius=0.0010,
                center=(0.0382, 0, zb + 0.0035), n=2))  # USB-C
    # ultrasonic module: blue housing, two silver transducers with mesh, eye LED domes
    xs = SONAR_X
    P.append(_p("sonar_pcb", "rbox", size=(0.0070, 0.0680, 0.0300), radius=0.0022,
                center=(xs, 0, 0.0310), n=3))
    P.append(_p("white", "rbox", size=(0.0020, 0.0300, 0.0040), radius=0.0008,
                center=(xs - 0.0042, 0, 0.0180), n=2))
    for side in (-1, 1):
        ey, ez = side * SONAR_EYE_Y, SONAR_EYE_Z
        P.append(_p("steel", "cyl", radius=0.0090, length=0.0140, segs=40, bevel=0.0006,
                    center=(xs + 0.0130, ey, ez), axis="x"))
        P.append(_p("mesh", "cyl", radius=0.0074, length=0.0004, segs=40, bevel=0,
                    center=(xs + 0.0198, ey, ez), axis="x"))
        for rr in (0.0030, 0.0053):
            P.append(_p("steel", "ring", r=rr, center=(xs + 0.0202, ey, ez), axis="x", segs=32))
        P.append(_p("steel", "cyl", radius=0.0010, length=0.0008, segs=12, bevel=0,
                    center=(xs + 0.0204, ey, ez), axis="x"))
    for fr in FRAMES:
        if fr.kind == "eye":
            P.append(_p("eye_led", "dome", radius=0.0022, center=fr.xyz, axis="x", segs=14))
    P.append(_p("pcb", "rbox", size=(0.0050, 0.0100, 0.0050), radius=0.0010,
                center=(xs - 0.0055, 0, 0.0300), n=2))
    for side in (-1, 1):
        P.append(_p("alu_edge", "cyl", radius=0.0035, length=0.0250, segs=20, bevel=0,
                    center=(xs, side * 0.0280, 0.0035), axis="z"))
    # quad colour sensor board under the front, four emitter/sensor pairs
    P.append(_p("pcb", "rbox", size=(0.0300, 0.0620, 0.0030), radius=0.0010,
                center=(QUAD_X, 0, QUAD_Z), n=2))
    for ix in (0, 1):
        for iy in range(4):
            P.append(_p("white", "rbox", size=(0.0058, 0.0100, 0.0012), radius=0.0003,
                        center=(0.0560 + ix * 0.0140, QUAD_SPOT_Y[iy], QUAD_Z - 0.0020), n=1))
    for side in (-1, 1):
        P.append(_p("steel", "cyl", radius=0.0020, length=0.0040, segs=12, bevel=0,
                    center=(QUAD_X, side * 0.0285, QUAD_Z + 0.0035), axis="z"))
    # ball caster at the rear
    cx, cz = CASTER_X_M, CASTER_RADIUS_M - WHEEL_RADIUS_M
    P.append(_p("steel", "rbox", size=(0.0198, 0.0198, 0.0198), radius=0.0099,
                center=(cx, 0, cz), n=6))
    P.append(_p("alu_edge", "cyl", radius=0.0075, length=0.0058, segs=24, bevel=0,
                center=(cx, 0, -0.0165), axis="z"))
    P.append(_p("plastic", "cyl", radius=0.0050, length=0.0045, segs=20, bevel=0,
                center=(cx, 0, -0.0106), axis="z"))
    return P
