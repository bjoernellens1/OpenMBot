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
WHEEL_RADIUS_M = 0.03225
WHEEL_WIDTH_M = 0.016
HALF_TRACK_M = 0.057            # tire centre to centreline; CAD complete wheel bbox centre is 0.055
WHEEL_TRACK_M = 2 * HALF_TRACK_M
WHEEL_MASS_KG = 0.03
# Nominal kinematics of the simulator, the dead-reckoning Calibration defaults and the firmware
# virtual robot. They predate the CAD-derived geometry above and differ from it (track 5 %, radius
# 7 %); many encoder-count fixtures encode them, so they stay until the bench wheel calibration
# decides one value. Kept here so the gap is one visible, tested place.
NOMINAL_WHEEL_TRACK_M = 0.12
NOMINAL_WHEEL_RADIUS_M = 0.03
BODY_MASS_KG = 0.4
BODY_BOX_M = (0.176, 0.130, 0.09493)  # CAD overall envelope; still a coarse collision/inertia proxy
BODY_BOX_CENTER_M = (0.020, 0.0, 0.015215)
BODY_RADIUS_M = 0.08            # footprint circle the simulator uses for wall contact
CASTER_RADIUS_M = 0.008
CASTER_MASS_KG = 0.01
CASTER_X_M = 0.06014            # CAD centre X; retain ground-tangent ball proxy for physics
SONAR_MAX_RANGE_M = 3.0

# Measured third-party STEP component AABBs in base_link, metres.
# Candidate contact envelopes only; not a continuous surface or measured physical extrinsics.
CONTACT_BOUNDS_M = {
    "chassis": ((-0.068, -0.046, -0.01325), (0.108, 0.046, 0.02568)),
    "shield": ((-0.033, -0.042, 0.01768), (0.077, 0.04296, 0.05668)),
    "cyberpi": ((-0.0315, -0.0425, 0.04368), (0.0035, 0.042, 0.06268)),
    "sonar": ((0.082, -0.029, 0.00375), (0.104, 0.029, 0.03975)),
    "quad": ((0.06564, -0.040, -0.02232), (0.08964, 0.040, -0.01207)),
    "left_tire": ((-0.03225, 0.049, -0.03225), (0.03225, 0.065, 0.03225)),
    "right_tire": ((-0.03225, -0.065, -0.03225), (0.03225, -0.049, 0.03225)),
}


def _z(mm_above_ground):
    """Height above the ground in mm -> z in base_link (the axle is one wheel radius up)."""
    return mm_above_ground / 1000.0 - WHEEL_RADIUS_M


# Part dimensions below are measured from product photos and a third-party STEP assembly (bounding boxes
# only; all geometry here is original). Sizes in mm in the part builders, metres in the constants.

# ----------------------------------------------------- CyberPi layout (base_link, metres)
# A dark bar lying crosswise at the rear-top (CAD envelope, excluding joystick):
# buttons at the robot-right end, a centred screen and a five-segment light bar on the rear face,
# the joystick at the robot-left end.
PI_X0, PI_X1, PI_Y0, PI_Y1 = -0.0315, 0.0035, -0.0425, 0.042
PI_Z0, PI_Z1 = 0.04368, 0.05768
BOARD_TOP_Z = PI_Z1                        # CyberPi top surface
SCREEN_X, SCREEN_Y = -0.013, -0.0015        # screen centre
SCREEN_SIZE_M = 0.030                      # square 1.44 inch panel, visible area
SCREEN_PX = 128
SCREEN_Z = BOARD_TOP_Z + 0.0020            # live pixel plane above the static screen details
LED_X = PI_X0 - 0.0007
LED_Z = BOARD_TOP_Z - 0.0058
LED_Y = tuple(0.0068 * (2 - k) for k in range(5))   # left to right as seen from behind the robot
LED_NAMES = ("led_red", "led_orange", "led_green", "led_cyan", "led_purple")
LED_COLORS = ((1.0, 0.1, 0.1), (1.0, 0.5, 0.1), (0.1, 1.0, 0.3), (0.1, 0.9, 1.0), (0.7, 0.2, 1.0))
JOY_XY = (-0.014, 0.028)
SPEAKER_XY = (-0.014, -0.027)              # estimated; actual grille needs PCB/photo registration
SHELL_X0, SHELL_X1, SHELL_HALF_Y = -0.033, 0.077, 0.04248
SHELL_Y_CENTER = 0.00048
# Internal packages are not resolved in the STEP. These are provisional visualization offsets.
IMU_XYZ = (-0.026, -0.002, (PI_Z0 + PI_Z1) / 2)
MIC_PORT_XYZ = (-0.002, 0.022, PI_Z1)  # exterior port estimate, NOT MEMS die position

# ------------------------------------------------- ultrasonic module (front) and eyes
SONAR_X = 0.0820                           # housing back face (housing is 11 mm deep)
SONAR_TUBE_FRONT_X = 0.104                # transducer front (measured)
SONAR_FACE_X = SONAR_TUBE_FRONT_X - 0.0007  # eye LEDs sit on the blue ring around the transducer
SONAR_EYE_Y = 0.0160                       # transducer centre offset from the centreline
SONAR_EYE_Z = 0.02675                     # transducer centres 59 mm above ground
EYE_RING_R = 0.0097                        # radius of the blue LED ring (mid of the annulus)
# Segment order matches firmware/core/lights.py EYE_SEGMENTS: 0-3 the robot's right eye, 4-7 the
# left; per eye clockwise seen from the front starting at the upper-left quarter.
_EYE_QUARTERS = ((-1, 1), (1, 1), (1, -1), (-1, -1))  # (viewer-right sign, up sign)

# ----------------------------------------------------------- quad colour sensor
QUAD_X, QUAD_Z = 0.07764, _z(17.5)          # CAD PCB centre; optical location remains provisional
QUAD_SPOT_Y = tuple(-0.0225 + k * 0.0150 for k in range(4))
QUAD_SPOT_Z = _z(11.0)  # optical height remains unverified                     # underside of the sensor patches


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
        Frame("imu_link", IMU_XYZ, kind="imu", meta={"estimated": True, "orientation_verified": False}),
        Frame("cyberpi_microphone", MIC_PORT_XYZ, kind="microphone",
              meta={"estimated": True, "origin": "estimated exterior acoustic port; not MEMS die"}),
        Frame("sonar_left", (SONAR_TUBE_FRONT_X, SONAR_EYE_Y, SONAR_EYE_Z), kind="transducer"),
        Frame("sonar_right", (SONAR_TUBE_FRONT_X, -SONAR_EYE_Y, SONAR_EYE_Z), kind="transducer"),
    ]
    f += _eye_frames()
    f.append(Frame(
        "cyberpi_screen", (SCREEN_X, SCREEN_Y, SCREEN_Z), (0.0, 0.0, -math.pi / 2), kind="screen",
        meta={"width_px": SCREEN_PX, "height_px": SCREEN_PX,
              "size_m": [SCREEN_SIZE_M, SCREEN_SIZE_M],
              "pixel_pitch_m": SCREEN_SIZE_M / SCREEN_PX,
              "origin": "centre of the visible area, on the emissive surface",
              "x_axis": "screen right (robot -Y); the viewer stands behind the robot",
              "y_axis": "screen up (robot +X)", "z_axis": "out of the screen (up)",
              "pixel_to_frame": "x = (col + 0.5 - w/2) * pitch, y = (h/2 - row - 0.5) * pitch"}))
    for k in range(5):
        f.append(Frame(f"cyberpi_led_{k}", (LED_X, LED_Y[k], LED_Z), (math.pi / 2, 0.0, -math.pi / 2), kind="led",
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
    "alu_blue": dict(color=(0.0, 0.35, 0.68), metallic=0.15, rough=0.4),   # bright anodised blue, sRGB ~(0,159,215)
    "alu_edge": dict(color=(0.04, 0.30, 0.62), metallic=0.4, rough=0.4),
    "plastic": dict(color=(0.045, 0.05, 0.06), metallic=0.0, rough=0.5),
    "sonar_body": dict(color=(0.035, 0.038, 0.045), metallic=0.0, rough=0.45),  # dark ultrasonic housing
    "pi_body": dict(color=(0.07, 0.075, 0.085), metallic=0.0, rough=0.6),      # dark CyberPi shell
    "shell_smoke": dict(color=(0.55, 0.62, 0.66), metallic=0.0, rough=0.08, alpha=0.32),  # smoked clear shell
    "pcb": dict(color=(0.03, 0.034, 0.042), metallic=0.1, rough=0.38),
    "rubber": dict(color=(0.09, 0.093, 0.10), metallic=0.0, rough=0.8),     # dark grey tyre
    "hub": dict(color=(0.13, 0.135, 0.145), metallic=0.0, rough=0.55),      # grey wheel face with the hole grid
    "motor": dict(color=(0.10, 0.50, 0.80), metallic=0.1, rough=0.5),       # blue encoder motor gearbox
    "steel": dict(color=(0.78, 0.8, 0.83), metallic=1.0, rough=0.28),
    "mesh": dict(color=(0.16, 0.17, 0.18), metallic=0.8, rough=0.55),
    "white": dict(color=(0.9, 0.92, 0.95), metallic=0.0, rough=0.45),
    "plate_hole": dict(color=(0.02, 0.08, 0.16), metallic=0.0, rough=0.8),   # holes in the blue bracket
    "hole": dict(color=(0.01, 0.012, 0.015), metallic=0.0, rough=0.8),
    "screen_bg": dict(color=(0.01, 0.02, 0.035), metallic=0.0, rough=0.2,
                      emissive=(0.02, 0.1, 0.2)),
    "screen_ui": dict(color=(0.1, 0.5, 0.8), metallic=0.0, rough=0.2, emissive=(0.25, 0.85, 1.0)),
    "screen_ui2": dict(color=(0.9, 0.55, 0.1), metallic=0.0, rough=0.2, emissive=(1.0, 0.65, 0.15)),
    "eye_ring": dict(color=(0.05, 0.25, 0.9), metallic=0.0, rough=0.3, emissive=(0.05, 0.25, 0.9)),  # blue LED ring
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
#   extrude(poly, plane, a0, a1, arc)      polygon (u, v[, corner radius]) in plane xz / yz, extruded a0..a1
#   disc(radius, center, axis, segs, flip) flat decal (cheap hole / mark)
#   lathe(profile, center, axis, segs)     closed (r, t) profile revolved about the axis
def _p(material, kind, **params):
    return (material, kind, params)


def _wheel_dims():
    return {"radius": WHEEL_RADIUS_M, "width": WHEEL_WIDTH_M, "bore_r": 0.0215,
            "hub_r": 0.0214, "hub_half_width": 0.0070, "hole_r": 0.0018, "hole_pitch": 0.0044,
            "hole_rings": 4}


WHEEL = _wheel_dims()


def wheel_hole_centres():
    """Hexagonal grid of small round holes in the wheel face, (x, z) in the wheel plane."""
    pitch = WHEEL["hole_pitch"]
    out = [(0.0, 0.0)]
    for ring in range(1, WHEEL["hole_rings"] + 1):
        for k in range(6 * ring):
            side, j = divmod(k, ring)
            a0 = math.radians(60 * side)
            a1 = math.radians(60 * (side + 1))
            c0 = (ring * pitch * math.cos(a0), ring * pitch * math.sin(a0))
            c1 = (ring * pitch * math.cos(a1), ring * pitch * math.sin(a1))
            out.append((c0[0] + (c1[0] - c0[0]) * j / ring, c0[1] + (c1[1] - c0[1]) * j / ring))
    return out


def _mm(*v):
    return tuple(x / 1000.0 for x in v)


# Side plate of the U-shaped aluminium bracket: (x, z above ground, corner radius) in mm.
_SIDE_PLATE = [(-28, 20, 0), (-66, 31, 4), (-68, 38, 2), (-68, 51, 5), (-63, 58, 5), (-54, 58, 3),
               (-38, 50, 3), (84, 50, 4), (96, 46, 3), (104, 42, 4), (108, 33, 6),
               (104, 24, 4), (100, 20, 3)]
_PLATE_Y0, _PLATE_Y1 = 0.044, 0.046
_HOLE_ROWS = (41.5, 33.0, 24.5)
_HOLE_XS = tuple(22 + 8.5 * k for k in range(8))
# larger holes in the two ears and the axle: (x, z, radius) in mm
_EAR_HOLES = [(-60, 54, 2.0), (-56, 49, 2.0), (-52, 45, 2.0), (-61, 38, 2.0), (-54, 35, 2.0), (-48, 34, 2.0),
              (-44, 40, 1.8), (0, 32, 4.5), (97, 33, 3.6)] + [
    (97 + 8 * math.cos(math.radians(45 * k)), 33 + 8 * math.sin(math.radians(45 * k)), 1.8) for k in range(8)]


def _side_plate_parts(P):
    poly = [(x / 1000.0, _z(z), r / 1000.0) for x, z, r in _SIDE_PLATE]
    for side in (-1, 1):
        y0, y1 = sorted((side * _PLATE_Y0, side * _PLATE_Y1))
        P.append(_p("alu_blue", "extrude", poly=poly, plane="xz", a0=y0, a1=y1, arc=4))
        holes = [(x, z, 1.8) for z in _HOLE_ROWS for x in _HOLE_XS if not (x > 80 and z > 40)] + _EAR_HOLES
        for x, z, r in holes:
            for face in (1, -1):
                yy = side * (_PLATE_Y1 + 0.0002) if face == 1 else side * (_PLATE_Y0 - 0.0002)
                P.append(_p("plate_hole", "disc", radius=r / 1000.0, segs=8, flip=(face * side < 0),
                            center=(x / 1000.0, yy, _z(z)), axis="y"))
        slot = [(-62, 46, 1.2), (-48, 37, 1.2), (-47, 40, 1.2), (-61, 49, 1.2)]
        P.append(_p("plate_hole", "extrude", poly=[(x / 1000, _z(z), r / 1000) for x, z, r in slot],
                    plane="xz", a0=y0 - 0.00016, a1=y1 + 0.00016, arc=2))


def _rear_parts(P):
    # Two halves meet on the centreline. Their inner edges leave the real bracket's open M-shaped cutout.
    half = [(0, 20, 0), (27, 20, 2), (43, 46, 2), (44, 51, 2), (0, 51, 0),
            (0, 37, 0), (10.5, 43, 1.4), (10.5, 26, 1.5), (7.5, 26, 1),
            (7.5, 37, 0.7), (0, 32, 0)]
    for side in (-1, 1):
        P.append(_p("alu_blue", "extrude", poly=[(side * y / 1000, _z(z), r / 1000) for y, z, r in half],
                    plane="yz", a0=-0.039, a1=-0.037, arc=2))
    for y in (-0.021, 0.012, 0.028):
        P.append(_p("plastic", "rbox", size=(0.003, 0.011, 0.005), radius=0.0007,
                    center=(-0.029, y, _z(67)), n=1))
    for y in (0.012, 0.028):
        for offset in (-0.003, -0.001, 0.001, 0.003):
            curve = [(-31, 68, 0.4), (-35, 67, 1.3), (-39, 61, 1.6), (-39, 56, 1.3),
                     (-34, 53, 1.3), (-30, 55, 0.5), (-31, 57, 0.5), (-34, 55, 1.0),
                     (-37, 57, 1.0), (-37, 60, 1.2), (-33, 65, 1.2), (-31, 66, 0.4)]
            centre = y + offset
            P.append(_p("hole", "extrude", poly=[(x / 1000, _z(z), r / 1000) for x, z, r in curve],
                        plane="xz", a0=centre - 0.0007, a1=centre + 0.0007, arc=2))


def body_parts():
    P = []
    # ---- U-shaped bent aluminium bracket: bottom plate, front web with the smile, rear lip, side plates
    P.append(_p("alu_blue", "rbox", size=(0.123, 0.088, 0.002), radius=0.0008,
                center=(0.0245, 0, _z(20.0)), n=1))
    P.append(_p("alu_blue", "rbox", size=(0.002, 0.088, 0.032), radius=0.0008,
                center=(SONAR_X - 0.001, 0, _z(35.0)), n=1))                 # front web immediately behind the sonar housing
    _side_plate_parts(P)
    _rear_parts(P)
    # smile and holes on the front web (front face x = 86 mm)
    smile = []
    for k in range(13):
        a = math.radians(205 + 130 * k / 12)
        smile.append((0.0112 * math.cos(a), _z(35.5) + 0.0112 * math.sin(a)))
    inner = [(0.0094 * math.cos(math.radians(205 + 130 * k / 12)), _z(35.5) + 0.0094 * math.sin(math.radians(205 + 130 * k / 12)))
             for k in range(13)]
    P.append(_p("hole", "extrude", poly=smile + inner[::-1], plane="yz", a0=SONAR_X, a1=SONAR_X + 0.0004, arc=1))
    for hy, hz in ((-0.0245, 42.0), (0.0245, 42.0), (-0.0245, 26.0), (0.0245, 26.0)):
        P.append(_p("hole", "disc", radius=0.0017, segs=12, center=(SONAR_X + 0.0001, hy, _z(hz)), axis="x"))
    # bottom plate slots / holes
    for hx in (-0.025, 0.0, 0.025, 0.05):
        for hy in (-0.030, 0.030):
            P.append(_p("hole", "disc", radius=0.003, segs=14, center=(hx, hy, _z(21.05)), axis="z"))
    # ---- blue encoder motors (point-symmetric as on the real robot), shaft to the wheel hub
    for side, cx in ((1, -0.011), (-1, 0.011)):
        y_out = side * 0.044
        P.append(_p("motor", "rbox", size=(0.040, 0.024, 0.026), radius=0.003,
                    center=(cx, side * 0.032, 0.0), n=2))              # gearbox next to the plate
        P.append(_p("motor", "rbox", size=(0.030, 0.034, 0.022), radius=0.004,
                    center=(cx, side * 0.003, 0.0), n=2))              # motor body towards the middle
        P.append(_p("steel", "cyl", radius=0.0030, length=0.0130, segs=20, bevel=0,
                    center=(0.0, side * 0.0505, 0.0), axis="y"))
        P.append(_p("steel", "cyl", radius=0.0048, length=0.0030, segs=20, bevel=0,
                    center=(0.0, side * 0.0475, 0.0), axis="y"))
    # ---- smoked transparent shield shell over the electronics (CAD envelope)
    shell = [(SHELL_X0 * 1000, 49.93, 3), (SHELL_X1 * 1000, 49.93, 3),
             (SHELL_X1 * 1000, 70, 3), (70, 77, 4), (60, 88.93, 5), (7, 88.93, 5),
             (7, 78, 3), (SHELL_X0 * 1000, 78, 4)]
    P.append(_p("shell_smoke", "extrude", poly=[(x / 1000.0, _z(z), r / 1000.0) for x, z, r in shell],
                plane="xz", a0=SHELL_Y_CENTER - SHELL_HALF_Y, a1=SHELL_Y_CENTER + SHELL_HALF_Y, arc=4))
    # inside the shell: logic board and a small battery pack, only partly visible
    P.append(_p("pcb", "rbox", size=(0.100, 0.074, 0.002), radius=0.0008, center=(0.025, 0, _z(52.0)), n=1))
    P.append(_p("plastic", "rbox", size=(0.034, 0.040, 0.014), radius=0.002, center=(0.040, 0, _z(60.0)), n=2))
    # ---- CyberPi: dark bar crosswise at the rear-top
    pw, pl = PI_X1 - PI_X0, PI_Y1 - PI_Y0
    P.append(_p("pi_body", "rbox", size=(pw, pl, PI_Z1 - PI_Z0), radius=0.0040,
                center=((PI_X0 + PI_X1) / 2, (PI_Y0 + PI_Y1) / 2, (PI_Z0 + PI_Z1) / 2), n=3))
    zt = BOARD_TOP_Z
    h = SCREEN_SIZE_M / 2
    sx0, sx1, sy0, sy1 = SCREEN_X - h, SCREEN_X + h, SCREEN_Y - h, SCREEN_Y + h
    P.append(_p("plastic", "rbox", size=(0.0325, 0.0325, 0.0010), radius=0.0020,
                center=(SCREEN_X, SCREEN_Y, zt + 0.0003), n=2))
    P.append(_p("screen_bg", "prism_rrect", x0=sx0, x1=sx1, y0=sy0, y1=sy1, r=0.0018, arc=4,
                z0=zt + 0.0006, z1=zt + 0.0015))
    P.append(_p("screen_ui", "prism_rrect", x0=sx0 + 0.0015, x1=sx1 - 0.0015, y0=SCREEN_Y + 0.0100,
                y1=SCREEN_Y + 0.0128, r=0.0008, arc=2, z0=zt + 0.0015, z1=zt + 0.0018))
    for k, hgt in enumerate((0.006, 0.010, 0.0075, 0.013, 0.009, 0.0115)):
        bx = sx0 + 0.0020 + k * 0.0042
        P.append(_p("screen_ui", "prism_rrect", x0=bx, x1=bx + 0.0030, y0=SCREEN_Y - 0.0125,
                    y1=SCREEN_Y - 0.0125 + hgt, r=0.0006, arc=2, z0=zt + 0.0015, z1=zt + 0.0018))
    P.append(_p("screen_ui2", "prism_rrect", x0=sx1 - 0.0070, x1=sx1 - 0.0030, y0=SCREEN_Y + 0.0040,
                y1=SCREEN_Y + 0.0080, r=0.0019, arc=6, z0=zt + 0.0015, z1=zt + 0.0018))
    # joystick (to 94 mm above ground) and buttons
    jx, jy = JOY_XY
    P.append(_p("steel", "cyl", radius=0.0070, length=0.0014, segs=28, bevel=0,
                center=(jx, jy, zt + 0.0007), axis="z"))
    P.append(_p("plastic", "cyl", radius=0.0026, length=0.0020, segs=20, bevel=0.0008,
                center=(jx, jy, zt + 0.0034), axis="z"))
    P.append(_p("button", "cyl", radius=0.0054, length=0.0016, segs=24, bevel=0.0004,
                center=(jx, jy, zt + 0.0042), axis="z"))
    for bx, by in ((-0.022, -0.038), (-0.006, -0.038)):
        P.append(_p("button", "cyl", radius=0.0033, length=0.0016, segs=20, bevel=0.0005,
                    center=(bx, by, zt + 0.0008), axis="z"))
    P.append(_p("button", "cyl", radius=0.0025, length=0.0016, segs=20, bevel=0.0005,
                center=(-0.006, 0.022, zt + 0.0008), axis="z"))
    P.append(_p("plastic", "rbox", size=(0.0014, 0.037, 0.0052), radius=0.0006,
                center=(LED_X + 0.0004, 0, LED_Z), n=1))
    # Five diffused light segments in the centre of one rear-facing bar.
    for k, key in enumerate(LED_NAMES):
        P.append(_p(key, "rbox", size=(0.001, 0.0058, 0.0028), radius=0.00035,
                    center=(LED_X - 0.0004, LED_Y[k], LED_Z), n=1))
    # speaker grille
    P.append(_p("hole", "disc", radius=0.0040, segs=20, center=(SPEAKER_XY[0], SPEAKER_XY[1], zt + 0.0002), axis="z"))
    for rr in (0.0015, 0.0028):
        P.append(_p("steel", "ring", r=rr, center=(SPEAKER_XY[0], SPEAKER_XY[1], zt + 0.0004),
                    axis="z", segs=24))
    # ---- ultrasonic module: dark housing with a tab below, two tubes with blue LED rings
    housing = [(-29, 72, 3.5), (29, 72, 3.5), (29, 49.0, 3.0), (12.0, 45.5, 1.5),
               (11.2, 40.0, 1.0), (7.0, 36.0, 2.0), (-7.0, 36.0, 2.0), (-11.2, 40.0, 1.0),
               (-12.0, 45.5, 1.5), (-29, 49.0, 3.0)]
    P.append(_p("sonar_body", "extrude", poly=[(y / 1000.0, _z(z), r / 1000.0) for y, z, r in housing],
                plane="yz", a0=SONAR_X, a1=SONAR_X + 0.0110, arc=4))
    for side in (-1, 1):
        ey, ez = side * SONAR_EYE_Y, SONAR_EYE_Z
        P.append(_p("sonar_body", "cyl", radius=0.011, length=0.0101, segs=40, bevel=0.0006,
                    center=(SONAR_TUBE_FRONT_X - 0.0009 - 0.00505, ey, ez), axis="x"))
        P.append(_p("eye_ring", "lathe", profile=[(0.0083, 0.0), (0.011, 0.0), (0.011, 0.0009), (0.0083, 0.0009)],
                    segs=40, center=(SONAR_TUBE_FRONT_X - 0.0009, ey, ez), axis="x"))
        P.append(_p("mesh", "cyl", radius=0.0083, length=0.0006, segs=40, bevel=0,
                    center=(SONAR_TUBE_FRONT_X - 0.0014, ey, ez), axis="x"))
        P.append(_p("steel", "ring", r=0.0045, center=(SONAR_TUBE_FRONT_X - 0.0010, ey, ez), axis="x", segs=32))
        P.append(_p("steel", "cyl", radius=0.0012, length=0.0006, segs=12, bevel=0,
                    center=(SONAR_TUBE_FRONT_X - 0.0010, ey, ez), axis="x"))
    for fr in FRAMES:
        if fr.kind == "eye":
            P.append(_p("eye_led", "dome", radius=0.0015, center=fr.xyz, axis="x", segs=12))
    # ---- quad colour sensor: dark board under the front with four sensor pods
    P.append(_p("pcb", "rbox", size=(0.024, 0.080, 0.00525), radius=0.0012,
                center=(QUAD_X, 0, -0.014695), n=2))
    for iy in range(4):
        P.append(_p("sonar_body", "rbox", size=(0.014, 0.010, 0.0036), radius=0.0010,
                    center=(QUAD_X, QUAD_SPOT_Y[iy], _z(12.0)), n=1))
        P.append(_p("white", "rbox", size=(0.0058, 0.0070, 0.0006), radius=0.0002,
                    center=(QUAD_X, QUAD_SPOT_Y[iy], QUAD_SPOT_Z + 0.0003), n=1))
    for side in (-1, 1):
        P.append(_p("steel", "cyl", radius=0.0020, length=0.0090, segs=12, bevel=0,
                    center=(QUAD_X, side * 0.0330, _z(23.0)), axis="z"))
    # ---- ground-tangent ball caster proxy on a small bracket under the front
    cx, cz = CASTER_X_M, CASTER_RADIUS_M - WHEEL_RADIUS_M
    P.append(_p("plastic", "rbox", size=(0.0160, 0.0160, 0.0160), radius=0.0080,
                center=(cx, 0, cz), n=6))
    P.append(_p("white", "rbox", size=(0.0240, 0.0280, 0.0040), radius=0.0012,
                center=(0.071, 0, _z(17.0)), n=1))
    P.append(_p("sonar_body", "lathe", profile=[(0.0, 0.0), (0.0040, 0.0), (0.0105, 0.0100), (0.0, 0.0100)],
                segs=24, center=(0.071, 0, _z(5.0)), axis="z"))
    return P

