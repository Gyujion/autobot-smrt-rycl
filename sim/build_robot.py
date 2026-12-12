"""Rebuild the robot asset sim/waffle/ from model/waffle.urdf (Isaac Sim URDF importer + asset transformer
layout), then write the robot's physics values into their layers. Run it after changing the URDF or a value below.

  ~/IsaacSim_venv/bin/python sim/build_robot.py

Layout (scenes reference waffle/waffle.usda; Physics variant physx by default):
  waffle.usda                    entry: base + variantSet Physics (none / physics / physx / mujoco)
  payloads/base.usda, robot.usda    hierarchy, robot schema
  payloads/sensors.usda             sensor frames + IMU, LiDAR (LDS-03), D435 camera (color + aligned depth), Pi camera
  payloads/poses.usda               named poses (Isaac Robot Poser), hand-authored: kept across rebuilds
  payloads/geometries.usd, instances.usda, materials.usda   meshes and looks
  payloads/Physics/physics.usda     engine-neutral: joints, masses, drives, physics materials + bindings
  payloads/Physics/physx.usda       physics.usda + PhysX-only attributes
  payloads/Physics/mujoco.usda      physics.usda + MuJoCo-only attributes
"""
import math
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
URDF = HERE.parent / 'model' / 'waffle.urdf'
OUT = HERE / 'waffle'
ROOT = '/waffle_rmx52'
DEG = math.pi / 180  # USD angular drive gains are per degree

# Robot physics values
# Wheel servo (XM430-W210, velocity mode, the firmware's default PI gains): the velocity drive's damping is the P term,
# fitted to the lifted real wheels' step response (measure/, 2026-11-29: 8 steps, dead time 35 ms, rms 4 % of the
# target speed; the earlier 2.0 reached the speed in one step). The I term is the virtual OpenCR's
# (WHEEL_I_STIFFNESS): an effort on the multi-turn wheel count, which a drive position target cannot follow across
# the wrapped angle.
WHEEL_DAMPING = 0.041     # Nm.s/rad
ARTICULATION_ITERATIONS = 8  # PhysX solver position iterations of the robot (velocity iterations stay 1)
WHEEL_MAX_FORCE = 3.0     # Nm, XM430-W210 stall torque ~3 Nm at 12 V (e-Manual)
WHEEL_MAX_VEL = 462.0     # deg/s = 77 rpm no-load at 12 V (e-Manual)
WHEEL_ARMATURE = 0.0020   # kg.m^2, ARM_ARMATURE scaled down by the gear ratio^2 (same motor, below)
# Arm (XM430-W350, position mode, the firmware leaves the default gains: Position P 800, I 0, D 0). The servo's P term
# maps position error to PWM: KPP = 800/128 PWM per pulse, PWM 885 = stall torque 4.1 Nm at 12 V, 4096 pulses/rev, so
# 6.25 * 4.1/885 / (2 pi/4096) = 18.9 Nm/rad, saturating at stall. Damping is the motor's back-EMF line (stall torque /
# no-load speed 46 rpm). Static holds on the real arm give ~20 Nm/rad (measure/, 2026-11-29).
ARM_STIFFNESS = 18.9      # Nm/rad
ARM_DAMPING = 1.04        # Nm.s/rad; the back-EMF line 4.1 Nm / 4.82 rad/s = 0.85, fitted 1.044 (ARM_ARMATURE)
ARM_MAX_FORCE = 4.1       # Nm
# Reflected rotor inertia, fitted with ARM_DAMPING on the real arm (2026-11-29): 16 profile-off 0.1 rad steps of
# measure/scripts/run.py arm, one shared value for joint1-4, a 1-DoF model of this drive (K 18.9, URDF link inertia, no
# friction like ARM_FRICTION); position rms 0.10-0.42 deg (0.13-0.50 deg with the earlier 0.90 / 0.0135, fitted with
# the then 0.104/0.119 Nm friction). The W210 (wheels) and
# W350 (arm) share the motor, so the wheels' armature is this one / (353.5/212.6)^2 (gear ratios, e-Manual).
# Gripper left out: through the 0.015 m/rad rack it would be ~200 kg of finger mass, and its damping is already tuned.
ARM_ARMATURE = 0.0055      # kg.m^2
# Gear friction (static, dynamic) in Nm per joint, none. Measured on the real arm (measure/, 2026-11-29): dynamic
# 0.10-0.12 Nm and static 0.25 Nm under load (about 0.75 x the gravity torque) on joint2/3, ~0 on joint1/4. The real
# gear friction holds the arm up (stow sag 0.43-1.14 deg vs 1.42 deg from gravity / stiffness), but PhysX joint friction
# opposes the drive, not the motion: on a joint the drive holds against gravity it adds to the sag (joint3 at stow
# 1.44 deg without friction, 1.97 with 0.17 Nm, 1.9-2.5 deg chattering with static 0.36 > dynamic 0.17; headless
# probe 2026-11-29). So none here: the virtual OpenCR puts the real gears' directional friction on the arm as an
# explicit effort (sim/exts/waffle.vopencr ARM_FRICTION_*, reports/2026-11-30 arm gear friction.md).
ARM_FRICTION = {}
# Gripper (XM430-W350 on the rack, 0.015 m per rad; the plugin writes Goal Current 80 = 0.215 A, current-based position
# mode set in the servo's EEPROM). Force cap = 0.215 A * 73.5 N/A per finger, from a grip test on another XM430-W350
# gripper (2026-10-28); the datasheet route (1.78 Nm/A / 0.015 m) gave 25.6 N. Stiffness and damping are the arm's
# values through r^2. ponytail: different linkage (crank-slide, not this rack); weigh the squeeze force and replace.
GRIPPER_STIFFNESS = ARM_STIFFNESS / 0.015 ** 2   # N/m, ~84 kN/m: closes force-limited, like the real one
GRIPPER_DAMPING = ARM_DAMPING / 0.015 ** 2 / 10  # N.s/m; /10 keeps the no-load closing speed (~70 mm/s)
GRIPPER_MAX_FORCE = 80 * 0.00269 * 73.5  # N, ~15.8
# Start pose: stow (set by eye in the Physics Inspector 2026-11-27) with joint2-4 3 deg against gravity, so the
# bringup's move to stow comes down onto it and the gear friction holds the arm up as on the real robot (stow sag
# 0.43 deg; lifted into stow it sags 1.5 deg, reports/2026-11-30 arm gear friction.md). Joint state and drive target:
# the arm holds there until the virtual OpenCR takes over (its servos start where the joints are). deg for joint1-4,
# m for the gripper fingers (the right one mimics the left).
STOW = {'joint1': 0.00013, 'joint2': -98.49847 + 3, 'joint3': 70.49233 - 3, 'joint4': 43.44737 - 3,
        'gripper_left_joint': -0.00184, 'gripper_right_joint': -0.00184}
# Frictions: estimates, not measured on this robot yet. PhysX has no rolling resistance on a sphere collider, so the
# ball caster drag is a small sliding friction; "min" keeps it whatever the floor is, "max" gives the tyre at least
# the floor's grip. Wheel experiment 2026-11-26 (0.1 m/s target): converter defaults 65 %, these values 99.9 %.
# Finger collision: the URDF's three boxes per finger (pad, root_a, root_b) replaced in sim by the finger's own visual
# meshes, split into convex pieces by PhysX (convexDecomposition). The boxes approximated the printed finger badly (root_a
# stuck 10 mm past the pad face; a grasped carton popped out, 2026-12-05); MoveIt keeps the URDF boxes.
FINGER_MESHES = {'gripper_left_link': ('rmx52_gripper_left_printed.stl', 'rmx52_gripper_left_pad.stl'),
                 'gripper_right_link': ('rmx52_gripper_right_printed.stl', 'rmx52_gripper_right_pad.stl')}
FINGER_HULLS = 16         # max convex pieces per finger
MATERIALS = {'caster_ball': (0.1, 0.08, 'min'), 'wheel_rubber': (0.9, 0.8, 'max')}  # static, dynamic, combine
BINDINGS = {'Geometry/base_footprint/caster_left_collision': 'caster_ball',
            'Geometry/base_footprint/caster_right_collision': 'caster_ball',
            'Geometry/base_footprint/wheel_left_link/wheel_left_collision': 'wheel_rubber',
            'Geometry/base_footprint/wheel_right_link/wheel_right_collision': 'wheel_rubber'}

# Sensors (payloads/sensors.usda), each under its URDF frame. Values from the datasheets; camera intrinsics are
# the real D435's color camera_info at 640x480 (measure/, 2026-11-29).
LIDAR = {  # LDS-03: 360 deg, 10 Hz, 4 kHz sampling (0.9 deg, 400 points), 0.05-12 m, +-20 mm; the real driver's range_min is 0.10
    'omni:sensor:tickRate': ('Float', 10.0), 'omni:sensor:Core:scanType': ('Token', 'ROTARY'),
    'omni:sensor:Core:scanRateBaseHz': ('UInt', 10), 'omni:sensor:Core:patternFiringRateHz': ('UInt', 4000),
    'omni:sensor:Core:numberOfChannels': ('UInt', 1), 'omni:sensor:Core:numberOfEmitters': ('UInt', 1),
    'omni:sensor:Core:maxReturns': ('UInt', 1), 'omni:sensor:Core:accumulateOutputs': ('Bool', True),
    'omni:sensor:Core:nearRangeM': ('Float', 0.10), 'omni:sensor:Core:farRangeM': ('Float', 12.0),
    # default 0.4 hid everything within 0.40 m (DOCK stops 0.37 m from the bin back wall, costmaps and collision_monitor
    # were blind there; docs/nav_handoff_rpp_lattice.md)
    'omni:sensor:Core:minDistBetweenEchosM': ('Float', 0.10),
    'omni:sensor:Core:rangeCount': ('UInt', 1), 'omni:sensor:Core:rangesMinM': ('FloatArray', [0.10]),
    'omni:sensor:Core:rangesMaxM': ('FloatArray', [12.0]), 'omni:sensor:Core:rangeAccuracyM': ('Float', 0.003),
    'omni:sensor:Core:azimuthErrorStd': ('Float', 0.0),
    'omni:sensor:Core:emitterState:s001:azimuthDeg': ('FloatArray', [0.0]),
    'omni:sensor:Core:emitterState:s001:elevationDeg': ('FloatArray', [0.0]),
    'omni:sensor:Core:emitterState:s001:channelId': ('UIntArray', [1]),
    'omni:sensor:Core:emitterState:s001:fireTimeNs': ('UIntArray', [0]),
}
LIDAR_TOPICS = ['/scan']
# Range noise: rangeAccuracyM above. The real LDS-03 reads 0.5-1.0 mm sd scan to scan at 0.3-1.0 m and 11-18 mm at
# 8.7 m (measure/, 2026-11-30); 0.02 (the datasheet's +-20 mm) gave sigma ~10 mm at any range. 0.003 aims at ~1.5 mm
# for the working range; RTX keeps it constant with range, so far returns are quieter than real.
# D435 depth noise (waffle.sensors): sigma(z) = k * z^2 with k = subpixel / (fx_IR * baseline), the stereo-matching
# error of the IR pair (also for the aligned depth, a reprojection of the same measurement); fx_IR = 385 px, baseline
# 50 mm. Subpixel 0.106 px (k 0.0055 /m): the real frame-to-frame std on a flat matte plane at 0.35-1.01 m, emitter on
# (virtual-waffle-rmx52 depth_plane.py, 2026-12-05; was 0.08, a typical RealSense value). The real grows a little faster
# (z^2.46): the sim is 0.2 mm high at 0.35 m and 0.6 mm low at 1.0 m. Not modelled: holes (none on that plane, 99.7-100 %
# filled; dark, glossy and edges untested) and the real's fixed ripple, 1.6-3.8 mm RMS off the plane after averaging.
DEPTH_NOISE = {'noise:depth_k_per_m': ('Float', 0.106 / (385.0 * 0.05))}
# ros:rgb_gain: the real D435 colour is auto exposure + auto white balance (realsense defaults). On the same carpet
# (teleop_twin bags 2026-12-02, 17k frames each) the real reads luma 145, R/G 0.99, B/G 0.98 and the sim (dome exposure
# 1.5) luma 85, R/G 1.02, B/G 1.05 (bluish). Gain = 145/85 over the dome 1.5 -> 1.7 (+0.2 EV, ~1.065 in sRGB), times
# the R/G, B/G ratios. The 2026-12-05 white board went the other way in R/G (real 0.93): white balance follows the
# scene, so this is a mean, not a fit. Rebuilt and rendered (autobot sim/scene.usda, dome exposure 1.7, 2026-12-06):
# carpet luma 142-145, R/G 0.99, B/G 0.97-0.98 (real 145, 0.99, 0.98) after +7 % on all three. A fixed gain clips
# whites the real auto exposure keeps (white board 255 here, real 155-160 on 2026-12-05).
# 2026-12-09, team teleop grid/combo frames, floor pixels only (with the Bayer noise and chroma NR below): floor a*/b*
# 0.00 / -0.07 (real -0.06 / -0.08); was a* -1.6 (greenish) at (1.66, 1.71, 1.58).
D435_RGB_GAIN = (1.706, 1.71, 1.600)
# ros:ae_target: with it the gain above is only white balance (R:G:B) and waffle.sensors runs an auto exposure
# to this whole-frame mean luma: the real D435 frames sit at 110-123 (median 118) on carpet, a white board filling the
# view, driving and teleop bags alike (2026-11-30 .. 12-05). Without it the fixed gain clipped a white board to 255.
D435_AE_TARGET = 118.0
# D435 colour look (waffle.sensors look.py, after the render): matched on the team teleop frames at START_POSE
# (logicat-teleop teleop_example ep_00000/1 frame 0, 640x480 q95) against the sim at START_POSE (2026-12-06).
# optics:defocus: the fixed-focus colour lens blurs what is a few cm from it. The finger's top edge (~10 cm), averaged
# over 30 columns, rises over 6 px (10-90 %) in the real frame and 2 px in the render; k 0.40 px per dioptre beyond
# the 0.4 m focus gives 6 px (sigma 3.1 px there, 6 px cap on the gripper body at ~4.5 cm, 0 on the floor). No base
# blur: the far carpet is crisper in the real frames (finer texture, colour noise), not softer.
# optics:shading_rg / _bg: the real lens shading, R/G and B/G of carpet pixels by radius, the same in all eight
# 2026-12-02 teleop_twin bags of this robot (40-200 frames each, the q60 topic a policy gets): R/G 0.90 at the centre
# to 1.02 at the corners (teal centre, reddish rim), B/G 0.97 to 1.02; the team robot similar (R/G 0.92 to 1.03). The
# render is flat (R/G 0.99-1.01, B/G 0.96-0.98). The R and B gains below take the rendered START_POSE frame (after the
# white balance and exposure) onto this robot's R/G and B/G at radius 0.1 .. 0.9, within 0.003 (3 fixed-point steps).
# noise:rgb: the real finger plastic reads 3.2 counts of fine grain at luma 40 (q95), the sim 2.9 before this (render
# sampling) and 1.7 after q60; sigma(I) = sqrt(2.5^2 + 0.05 I): 2.9 at 40, 3.6 at 130 before the JPEG.
# ros:tone: left at (1, 1): on carpet alone the real and the sim already agree (RGB 132/131/131 vs 134/136/132,
# saturation 11.5 vs 7.3); the stronger contrast and colour of whole sim frames came from their content (red cans,
# boxes, the near gripper), not the camera. The real carpet's finer texture (high-pass 11.4 vs 4.1) is the floor
# asset's texture, not the camera, and is not faked here.
# 2026-12-09 (team grid + combo frames, floor-only metrics, sim_vla_stats / vla sim dataset): k 0.40 blurred a can at
# the end pose by 3 px where the real one reads its print -> k 0.15. Base 0.35 px: with DLAA (run_virtual) the far
# carpet speckle was 1 px wide at 1.5 x the real contrast; 0.35 + the Bayer demosaic gives 2 px and 8.0 (real 2 px, 8.4).
# noise:bayer: the noise goes on the RGGB mosaic and is demosaiced (look.py), so its colour blobs survive the JPEG
# (floor colour speckle real 0.75, per-pixel noise 0.57, Bayer 0.89). noise:chroma_nr 0.7: the ISP's chroma noise
# reduction, colour blobs 0.89 -> 0.80 (real 0.77) with the luma grain kept (gripper plastic 1.47, real 1.59; cutting
# noise:rgb instead took the grain to 1.08).
D435_LOOK = {'optics:defocus': ('Float3', (0.15, 0.4, 0.35)), 'noise:rgb': ('Float2', (2.5, 0.05)), 'ros:tone': ('Float2', (1.0, 1.0)),
             'noise:bayer': ('Bool', True), 'noise:chroma_nr': ('Float', 0.7),
             'optics:shading_rg': ('FloatArray', [0.913, 0.953, 1.002, 1.044, 1.043]),
             'optics:shading_bg': ('FloatArray', [0.997, 1.013, 1.019, 1.022, 1.062])}
# ros:jpeg_quality: the robot's compressed colour (config/d435.yaml 60, robot.launch.py Pi camera 80), so a policy sees the
# same JPEG artefacts in the sim.
# frame: (prim name under the frame (what the viewport's camera list shows), (fx, fy, cx, cy) in px at 640x480,
# [(topic, encoding, frame_id or None = this frame)], extra attributes). One camera prim per D435: the color stream and
# the depth aligned to it (realsense2_camera's align_depth result) come from the same render product. The raw depth
# (/camera/wrist/depth/image_rect_raw) is left out: it would need a second render product at the depth frame, and nothing
# subscribes to it. Add camera_infra1/2_optical_frame entries (mono8, infra2 with 'ros:baseline_m') for stereo cuVSLAM.
# Pi camera: the real camera_info at 640x480 from the full sensor (sensor_mode 1640:1232), checkerboard calibration
# 2026-12-03 (ros2_ws/src/waffle_bringup/config/pi_camera.yaml): 65.5 x 51.5 deg (the datasheet's 3.04 mm gave 62 deg).
# Since 2026-12-04 the camera hangs upside down and camera_ros turns the image 180 deg (orientation 180), so the
# principal point is mirrored: cx' = 639 - cx, cy' = 479 - cy (pi_camera.yaml); the URDF optical frame stays upright.
# Its lens distortion (k1 0.131, k2 -0.211: at most ~6 px at the image edge) is not modelled; the sim camera is a pinhole.
CAMERAS = {'camera_color_optical_frame': ('d435', (606.29, 605.92, 323.38, 240.73),
                                          [('/camera/wrist/color/image_raw', 'rgb8', None),
                                           ('/camera/wrist/aligned_depth_to_color/image_raw', '16UC1', None)],
                                          {**DEPTH_NOISE, 'ros:jpeg_quality': ('Int', 60), 'ros:rgb_gain': ('Float3', D435_RGB_GAIN),
                                           'ros:ae_target': ('Float', D435_AE_TARGET), **D435_LOOK}),
           'pi_camera_optical_frame': ('pi_camera', (497.38, 497.06, 316.68, 232.57),
                                       [('/camera/front/image_raw', 'rgb8', None)], {'ros:jpeg_quality': ('Int', 80)})}
# The real D435 runs 640x480 at 15 fps (team choice, 2026-12-02; robot.launch.py realsense profiles); the Pi camera
# uses the same size and rate (2026-12-03)
CAMERA_SIZE, CAMERA_RATE, CAMERA_CLIP = (640, 480), 15.0, (0.001, 10.0)
# Image stamp -> delivery on the real cameras, longer than /joint_states, per camera prim; waffle.sensors holds each
# frame this long, stamp kept. D435: 97 ms with the wrist D435 on the Pi bringup at 15 fps, compressed image and
# camera_info alike, p10-p90 within 10 ms (virtual-waffle-rmx52 camera_latency.py, 2026-12-03, Wi-Fi ping 7 ms; earlier
# 83 ms on 12-02 on a poor Wi-Fi, 58 ms at 30 fps). Pi camera: its stamp is the node time after exposure and the ISP,
# so 14 ms stamp -> arrival plus about 35 ms capture (the arm swinging in its picture against /joint_states,
# virtual-waffle-rmx52 camera_capture_delay.py, 3 runs 29-40 ms on the tape position, +-15 ms over the methods; the same
# method gives the D435 18-34 ms, so either its stamp is that late or the method leans that way) = 50 ms.
CAMERA_LATENCY = {'d435': 0.097, 'pi_camera': 0.050}  # s
# ICM-20648 as the firmware configures it (gyro DLPF 51 Hz, accel 50 Hz): white noise = datasheet noise density x
# sqrt(bandwidth) (0.015 dps/sqrt(Hz), 230 ug/sqrt(Hz)); gyro bias = datasheet initial tolerance (+-5 dps) taken as
# 3 sigma, drawn once per board power-on (the firmware's boot calibration removes it, as on the robot). Accelerometer
# bias: what is left after the firmware's offset correction on the real board (IMU_ACC_BIAS, measure/ 2026-11-29:
# x -0.004, y -0.023 m/s^2 at rest), 2.5 mg.
IMU_NOISE = {'noise:gyro_std_dps': ('Float', 0.015 * 51 ** 0.5), 'noise:accel_std_g': ('Float', 230e-6 * 50 ** 0.5),
             'noise:gyro_bias_dps': ('Float', 5.0 / 3), 'noise:accel_bias_g': ('Float', 0.0025)}
# Look per URDF material: linear diffuse colour, metallic, roughness (the importer leaves every one at 0 / 0.5)
# Black parts: 0.02 rendered the gripper at sRGB ~32 in the wrist D435 against the real's dark grey ~53 (same pose,
# carpet at the same brightness, capture_delay 2026-12-03 vs sim 2026-12-06). It also mattered to the auto exposure
# (waffle.sensors): the gripper fills ~20 % of that view, so too dark a gripper brightened everything else ~4 %.
# 0.06 then came out at ~63 once the auto exposure and the colour look ran (2026-12-06, START_POSE, carpet ~135),
# brighter than the real for its carpet: this robot's 2026-12-02 teleop_twin bags 55-65 (median 60) on carpet ~145,
# capture_delay 53, the team robot 40 on 134. 0.036 (x0.6 linear, ~x0.79 in sRGB) aims at ~50.
# black plastics at roughness 0.9 (was 0.55): the sheen mirrored the bright HDRI and the gripper came out grey in the
# wrist frames, the real one is black (dark-pixel share 0.04 -> 0.08, real 0.12; 2026-12-09)
LOOKS = {'light_black': ((0.036, 0.036, 0.04), 0.0, 0.9), 'rmx_servo': ((0.036, 0.036, 0.04), 0.0, 0.9),
         'rmx_frame': ((0.036, 0.036, 0.04), 0.0, 0.9), 'rmx_printed': ((0.036, 0.036, 0.04), 0.0, 0.9),
         'rmx_pad': ((0.027, 0.027, 0.027), 0.0, 0.9), 'rubber_black': ((0.027, 0.027, 0.027), 0.0, 0.9),
         # steel and rmx_screw share one colour, so the asset transformer keeps one material for both (whichever it meets first)
         'steel': ((0.85, 0.85, 0.86), 1.0, 0.15), 'rmx_screw': ((0.85, 0.85, 0.86), 1.0, 0.15),
         'aluminum': ((0.72, 0.73, 0.75), 1.0, 0.45), 'mount_white': ((0.75, 0.75, 0.71), 0.0, 0.5)}

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': True})
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402


def frame_pose(frame):
    """Body a URDF frame's fixed-joint chain merges into, and the frame's pose in it (row-vector Gf matrix)."""
    joints = {j.find('child').get('link'): j for j in ET.parse(URDF).findall('joint')}
    m = Gf.Matrix4d(1)
    while frame in joints and joints[frame].get('type') == 'fixed':
        o = joints[frame].find('origin')
        r, p, y = [math.degrees(float(v)) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        t = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), r) * Gf.Rotation(Gf.Vec3d.YAxis(), p)
                                     * Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        t.SetTranslateOnly(Gf.Vec3d(*[float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]))
        m, frame = m * t, joints[frame].find('parent').get('link')
    return frame, m


def read_stl(path):
    """STL (ascii or binary) → (points, triangle indices), vertices merged, in metres (the URDF meshes are mm)"""
    import struct
    import numpy as np
    b = path.read_bytes()
    if b[:5] == b'solid' and b'facet' in b[:300]:
        v = np.array([[float(x) for x in ln.split()[1:4]] for ln in b.decode(errors='ignore').splitlines()
                      if ln.strip().startswith('vertex')])
    else:
        n = struct.unpack('<I', b[80:84])[0]
        v = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v']
        v = v.reshape(-1, 3).astype(float)
    pts, idx = np.unique(np.round(v * 0.001, 7), axis=0, return_inverse=True)
    return pts, idx.reshape(-1)


def finger_hulls():
    """Finger collision from the visual meshes (FINGER_MESHES): box colliders off, one guide Mesh per finger with
    convexDecomposition. Engine-neutral part in physics.usda, the PhysX decomposition settings in physx.usda."""
    import numpy as np
    full = Usd.Stage.Open(str(OUT / 'waffle.usda'))
    links = {p.GetName(): p.GetPath() for p in full.Traverse() if p.GetName() in FINGER_MESHES}
    boxes = {name: [c.GetPath() for c in Usd.PrimRange(full.GetPrimAtPath(path)) if c.HasAPI(UsdPhysics.CollisionAPI)]
             for name, path in links.items()}
    st = Usd.Stage.Open(str(OUT / 'payloads' / 'Physics' / 'physics.usda'))
    for name, path in links.items():
        for box in boxes[name]:
            UsdPhysics.CollisionAPI.Apply(st.OverridePrim(box)).CreateCollisionEnabledAttr(False)
        P, I = [], []
        for f in FINGER_MESHES[name]:
            pts, idx = read_stl(URDF.parent / 'meshes' / 'open_manipulator_x' / f)
            I.append(idx + sum(len(p) for p in P)); P.append(pts)
        P, I = np.vstack(P), np.concatenate(I)
        mesh = UsdGeom.Mesh.Define(st, path.AppendChild('finger_hull_collision'))
        mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in P])
        mesh.CreateFaceVertexCountsAttr([3] * (len(I) // 3))
        mesh.CreateFaceVertexIndicesAttr(I.tolist())
        mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexDecomposition)
        for p in path.GetPrefixes():  # Define() made the ancestors defs; they only add to base.usda
            st.GetPrimAtPath(p).SetSpecifier(Sdf.SpecifierOver)
    # The fingers never touch each other: the printed roots met at pad gap ~21 mm (joint +0.7 mm, current cap) where the
    # real gripper closes to 15 mm (joint -6.1 mm, 2026-12-05), so the joint limit ends the close as on the robot.
    UsdPhysics.FilteredPairsAPI.Apply(st.OverridePrim(links['gripper_left_link'])).CreateFilteredPairsRel().SetTargets(
        [links['gripper_right_link']])
    st.GetRootLayer().Save()
    px = Usd.Stage.Open(str(OUT / 'payloads' / 'Physics' / 'physx.usda'))
    for path in links.values():
        cd = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(px.OverridePrim(path.AppendChild('finger_hull_collision')))
        cd.CreateMaxConvexHullsAttr(FINGER_HULLS)
        cd.CreateHullVertexLimitAttr(64)
        cd.CreateShrinkWrapAttr(True)
    px.GetRootLayer().Save()


def write_sensors(path):
    st = Usd.Stage.CreateNew(str(path))
    st.GetRootLayer().documentation = 'waffle-rmx52 sensors, built by sim/build_robot.py (frames named as in the URDF / TF)'
    # body prim path per link name in the importer's hierarchy (the D435 sits on link5, the rest on base_footprint)
    hierarchy = Usd.Stage.Open(str(path.parent / 'base.usda'))
    bodies = {p.GetName(): p.GetPath() for p in hierarchy.Traverse() if p.GetPath().HasPrefix(Sdf.Path(f'{ROOT}/Geometry'))}
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    st.SetDefaultPrim(st.OverridePrim(ROOT))

    used = set()

    def frame(name):
        body, pose = frame_pose(name)
        used.add(bodies[body])
        xf = UsdGeom.Xform.Define(st, bodies[body].AppendChild(name))
        xf.AddTransformOp().Set(pose)
        return xf.GetPath()

    imu = st.DefinePrim(frame('imu_link').AppendChild('imu'), 'IsaacImuSensor')  # waffle.vopencr (OpenCR IMU chip)
    for name, (kind, value) in IMU_NOISE.items():
        imu.CreateAttribute(name, getattr(Sdf.ValueTypeNames, kind)).Set(value)
    lidar = st.DefinePrim(frame('base_scan').AppendChild('lidar'), 'OmniLidar')
    for api in ('OmniSensorGenericLidarCoreAPI', 'OmniSensorGenericLidarCoreEmitterStateAPI:s001'):
        lidar.AddAppliedSchema(api)
    for name, (kind, value) in LIDAR.items():
        lidar.CreateAttribute(name, getattr(Sdf.ValueTypeNames, kind)).Set(value)
    lidar.CreateAttribute('ros:topics', Sdf.ValueTypeNames.StringArray).Set(LIDAR_TOPICS)  # waffle.sensors
    w, h = CAMERA_SIZE
    # Camera frames are render viewpoints only: their TF comes from the URDF (robot_state_publisher, mode:=virtual)
    for name, (prim_name, (fx, fy, cx, cy), outputs, extra) in CAMERAS.items():
        cam = UsdGeom.Camera.Define(st, frame(name).AppendChild(prim_name))
        cam.AddRotateXOp().Set(180.0)  # USD camera looks down -Z with +Y up; ROS optical frame is +Z forward, +Y down
        aperture = 20.955  # mm; any value works, focal length follows from fx
        # pixel pitch aperture / w; principal point as an aperture offset. Horizontal: a positive offset moves the
        # film right, so the axis lands left of centre, hence -(cx - w/2); vertical (USD +Y up, image rows down): +.
        # Checked with a board in the render (sim/checks/camera_board.py, 2026-12-03: the old +(cx - w/2) put the
        # corners 2 (cx - w/2) = 4.6 px off in x on the Pi camera)
        focal = fx * aperture / w
        cam.CreateHorizontalApertureAttr(aperture)
        cam.CreateVerticalApertureAttr(focal * h / fy)
        cam.CreateFocalLengthAttr(focal)
        cam.CreateHorizontalApertureOffsetAttr(-(cx - w / 2) * aperture / w)
        cam.CreateVerticalApertureOffsetAttr((cy - h / 2) * focal / fy)
        cam.CreateClippingRangeAttr(Gf.Vec2f(*CAMERA_CLIP))
        prim = cam.GetPrim()  # waffle.sensors publishes these
        prim.CreateAttribute('ros:topics', Sdf.ValueTypeNames.StringArray).Set([t for t, _, _ in outputs])
        prim.CreateAttribute('ros:encodings', Sdf.ValueTypeNames.TokenArray).Set([e for _, e, _ in outputs])
        prim.CreateAttribute('ros:frame_ids', Sdf.ValueTypeNames.StringArray).Set([f or name for _, _, f in outputs])
        prim.CreateAttribute('ros:resolution', Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(w, h))
        prim.CreateAttribute('ros:rate', Sdf.ValueTypeNames.Float).Set(CAMERA_RATE)
        prim.CreateAttribute('ros:latency_s', Sdf.ValueTypeNames.Float).Set(CAMERA_LATENCY[prim_name])
        for attr, (kind, value) in extra.items():
            prim.CreateAttribute(attr, getattr(Sdf.ValueTypeNames, kind)).Set(value)
    for body in used:  # Define() made the bodies and their ancestors defs; they only add to base.usda
        for p in body.GetPrefixes():
            st.GetPrimAtPath(p).SetSpecifier(Sdf.SpecifierOver)
    st.GetRootLayer().Save()

try:
    with tempfile.TemporaryDirectory() as tmp:
        entry = Path(URDFImporter(URDFImporterConfig(
            urdf_path=str(URDF), usd_path=tmp, merge_fixed_joints=True, fix_base=False, run_asset_transformer=True,
            joint_target_type={'wheel_.*': 'velocity', 'joint[1-4]': 'position', 'gripper_left_joint': 'position'},
            override_joint_stiffness={'wheel_.*': 0., 'joint[1-4]': ARM_STIFFNESS, 'gripper_left_joint': GRIPPER_STIFFNESS},
            override_joint_damping={'wheel_.*': 1., 'joint[1-4]': ARM_DAMPING, 'gripper_left_joint': GRIPPER_DAMPING})).import_urdf())
        poses = OUT / 'payloads' / 'poses.usda'  # hand-authored named poses: kept across rebuilds
        kept = poses.read_text() if poses.exists() else None
        shutil.rmtree(OUT, ignore_errors=True)
        shutil.copytree(entry.parent, OUT, ignore=shutil.ignore_patterns('.asset-transformer*'))
        (OUT / entry.name).rename(OUT / 'waffle.usda')
        if kept is not None:
            poses.write_text(kept)

    st = Usd.Stage.Open(str(OUT / 'waffle.usda'))
    st.GetPrimAtPath(ROOT).GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
    st.GetRootLayer().documentation = ('waffle-rmx52 robot asset, built by sim/build_robot.py. Physics variant: physx by '
                                       'default. Robot physics values: payloads/Physics/physics.usda and physx.usda. '
                                       'Named poses: payloads/poses.usda (kept across rebuilds).')
    if (OUT / 'payloads' / 'poses.usda').exists():
        st.GetRootLayer().subLayerPaths.append('./payloads/poses.usda')
    st.GetRootLayer().Save()
    base = Sdf.Layer.FindOrOpen(str(OUT / 'payloads' / 'base.usda'))
    base.documentation = 'waffle-rmx52 geometry hierarchy (asset transformer output)'  # drops the temp path it records
    base.Save()

    st = Usd.Stage.Open(str(OUT / 'payloads' / 'Physics' / 'physics.usda'))
    for j in ('wheel_left_joint', 'wheel_right_joint'):
        drive = UsdPhysics.DriveAPI.Get(st.GetPrimAtPath(f'{ROOT}/Physics/{j}'), 'angular')
        drive.GetDampingAttr().Set(WHEEL_DAMPING * DEG)
        drive.CreateMaxForceAttr(WHEEL_MAX_FORCE)
    for j in ('joint1', 'joint2', 'joint3', 'joint4'):  # URDF effort="1" would cap the arm below its own weight
        UsdPhysics.DriveAPI.Get(st.GetPrimAtPath(f'{ROOT}/Physics/{j}'), 'angular').CreateMaxForceAttr(ARM_MAX_FORCE)
    UsdPhysics.DriveAPI.Get(st.GetPrimAtPath(f'{ROOT}/Physics/gripper_left_joint'), 'linear').CreateMaxForceAttr(
        GRIPPER_MAX_FORCE)
    for j, value in STOW.items():
        kind = 'linear' if j.startswith('gripper') else 'angular'
        joint = st.GetPrimAtPath(f'{ROOT}/Physics/{j}')
        UsdPhysics.DriveAPI.Get(joint, kind).CreateTargetPositionAttr(value)
        joint.CreateAttribute(f'state:{kind}:physics:position', Sdf.ValueTypeNames.Float).Set(value)
    for name, (static, dynamic, _) in MATERIALS.items():
        api = UsdPhysics.MaterialAPI.Apply(UsdShade.Material.Define(st, f'{ROOT}/PhysicsMaterials/{name}').GetPrim())
        api.CreateStaticFrictionAttr(static)
        api.CreateDynamicFrictionAttr(dynamic)
        api.CreateRestitutionAttr(0.0)
    for path, name in BINDINGS.items():
        UsdShade.MaterialBindingAPI.Apply(st.OverridePrim(f'{ROOT}/{path}')).Bind(
            UsdShade.Material(st.GetPrimAtPath(f'{ROOT}/PhysicsMaterials/{name}')),
            UsdShade.Tokens.strongerThanDescendants, 'physics')
    st.GetRootLayer().Save()

    st = Usd.Stage.Open(str(OUT / 'payloads' / 'Physics' / 'physx.usda'))
    art = PhysxSchema.PhysxArticulationAPI.Apply(st.OverridePrim(f'{ROOT}/Geometry/base_footprint'))
    # Arm against body, LiDAR, camera: explicit, so it does not hang on the schema default
    art.CreateEnabledSelfCollisionsAttr(True)
    # Solver position iterations: the importer's 32 made the awake robot cost ~2.5 ms per 200 Hz step (headless run
    # 1.4 x real time at most); 8 converges the drives and contacts of one robot the same (sim/checks, measure runs,
    # 2026-12-01) for ~1.2 ms. ARTICULATION_ITERATIONS above.
    art.CreateSolverPositionIterationCountAttr(ARTICULATION_ITERATIONS)
    for j in ('wheel_left_joint', 'wheel_right_joint'):
        px = PhysxSchema.PhysxJointAPI.Apply(st.OverridePrim(f'{ROOT}/Physics/{j}'))
        px.CreateMaxJointVelocityAttr(WHEEL_MAX_VEL)
        px.CreateArmatureAttr(WHEEL_ARMATURE)
    for j in ('joint1', 'joint2', 'joint3', 'joint4'):
        prim = st.OverridePrim(f'{ROOT}/Physics/{j}')
        PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr(ARM_ARMATURE)
        if j in ARM_FRICTION:  # per-axis joint friction, as isaacsim.robot_setup.sysid writes it
            prim.ApplyAPI('PhysxJointAxisAPI', 'angular')
            for attr, value in zip(('staticFrictionEffort', 'dynamicFrictionEffort'), ARM_FRICTION[j]):
                prim.CreateAttribute(f'physxJointAxis:angular:{attr}', Sdf.ValueTypeNames.Float).Set(value)
    for name, (_, _, combine) in MATERIALS.items():
        PhysxSchema.PhysxMaterialAPI.Apply(st.OverridePrim(f'{ROOT}/PhysicsMaterials/{name}')).CreateFrictionCombineModeAttr(combine)
    st.GetRootLayer().Save()
    looks = Sdf.Layer.FindOrOpen(str(OUT / 'payloads' / 'materials.usda'))
    for name, (color, metallic, roughness) in LOOKS.items():
        mat = looks.GetPrimAtPath(f'/Materials/{name}')
        if mat is None:  # merged into a same-colour material
            continue
        mat.attributes['inputs:diffuseColor'].default = Gf.Vec3f(*color)
        mat.attributes['inputs:metallic'].default = metallic
        mat.attributes['inputs:roughness'].default = roughness
    looks.Save()
    finger_hulls()
    write_sensors(OUT / 'payloads' / 'sensors.usda')
    base = Sdf.Layer.FindOrOpen(str(OUT / 'payloads' / 'base.usda'))
    base.subLayerPaths.append('./sensors.usda')
    base.Save()
    print(f'built {OUT}/waffle.usda', flush=True)
except BaseException:
    import traceback
    traceback.print_exc()  # app.close() exits the process; print first so a failed build is visible
    raise
finally:
    app.close()
