"""Camera check of the Isaac virtual robot, headless: does each sim camera render what its camera_info says? A checkerboard
(9x6 inner corners, squares sized to the view) is placed in front of each camera at a known pose, tilted; its corners are found in
the published image and compared with their projection through the published camera_info K and the optical frame's
world pose. A focal length or principal point lost in build_robot.py's K -> USD aperture conversion shows here.

  source /opt/ros/lyrical/setup.bash
  ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST $ISAAC_SIM_PYTHON sim/checks/camera_board.py

Images and the corners drawn go to /tmp/camera_board_<camera>.png.
"""
from pathlib import Path

import numpy as np
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'disable_viewport_updates': True})
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from pxr import Gf, UsdGeom, UsdShade, Sdf, Vt  # noqa: E402

import cv2  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

R = Path(__file__).resolve().parents[2]
PATTERN = (9, 6)
CAMERAS = {  # optical frame prim name: (image topic, board centre off the axis (x, y per m of distance: y up < 0, clear
    # of the gripper in the D435), tilt about x, y deg)
    'pi_camera_optical_frame': ('/camera/front/image_raw', (0.08, -0.05), (12, -20)),
    'camera_color_optical_frame': ('/camera/wrist/color/image_raw', (-0.15, -0.28), (-15, 18)),
}

m = omni.kit.app.get_app().get_extension_manager()
m.add_path(str(R / 'sim/exts'))
import carb.settings  # noqa: E402
carb.settings.get_settings().set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0 0')  # baselines without the hidden sag
for e in ('waffle.vopencr', 'waffle.sensors'):
    m.set_extension_enabled_immediate(e, True)
omni.usd.get_context().open_stage(str(R / 'sim/scene.usda'))
stage = omni.usd.get_context().get_stage()
RenderingManager.set_dt(0.01)


def prim_named(name):
    return next(p for p in stage.Traverse() if p.GetName() == name)


def world(prim):
    """4x4 world pose (column vectors) of a prim."""
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T


def material(path, rgb):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f'{path}/s')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.9)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat


def quad(path, x0, y0, x1, y1, z, mat):
    """Quad in the board plane (board x right, y down, z away from the camera); the face toward the camera (-z)."""
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(x0, y0, z), Gf.Vec3f(x1, y0, z), Gf.Vec3f(x1, y1, z),
                                         Gf.Vec3f(x0, y1, z)]))
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateDoubleSidedAttr(True)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


white, black = material('/World/BoardLooks/white', (0.8, 0.8, 0.8)), material('/World/BoardLooks/black', (0.02, 0.02, 0.02))


def place_board(frame, offset, tilt, fx):
    """Board in front of the optical frame as it is now, sized to fill about 60 % of the image width, closer than the
    floor along the view; returns its prim path, its world pose (origin = first inner corner) and the square size."""
    T_cam = world(prim_named(frame))
    look = T_cam[:3, 2]
    dist = 0.5 if look[2] > -0.05 else min(0.5, 0.7 * T_cam[2, 3] / -look[2])
    square = min(0.04, 0.6 * dist * 640 / fx / 10)
    rot = cv2.Rodrigues(np.radians([tilt[0], 0, 0]))[0] @ cv2.Rodrigues(np.radians([0, tilt[1], 0]))[0]
    T_board = np.eye(4)
    T_board[:3, :3] = rot
    T_board[:3, 3] = np.array([offset[0] * dist, offset[1] * dist, dist]) - rot @ [4 * square, 2.5 * square, 0]
    root = f'/World/Board_{frame}'
    xf = UsdGeom.Xform.Define(stage, root)
    xf.AddTransformOp().Set(Gf.Matrix4d(*(T_cam @ T_board).T.ravel().tolist()))
    quad(f'{root}/back', -2 * square, -2 * square, 10 * square, 7 * square, 0.001, white)  # white border
    k = 0
    for j in range(-1, 6):
        for i in range(-1, 9):
            if (i + j) % 2 == 0:
                quad(f'{root}/sq{k}', i * square, j * square, (i + 1) * square, (j + 1) * square, 0.0, black)
                k += 1
    return root, T_cam @ T_board, square


if not rclpy.ok():  # waffle.sensors already started rclpy in this process
    rclpy.init()
node = rclpy.create_node('camera_board_check')
got = {}
qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
for frame, (topic, _, _) in CAMERAS.items():
    node.create_subscription(Image, topic, lambda msg, f=frame: got.__setitem__(f, msg), qos)
    node.create_subscription(CameraInfo, topic.rsplit('/', 1)[0] + '/camera_info',
                             lambda msg, f=frame: got.__setitem__(f + '_info', msg), 10)
tl = omni.timeline.get_timeline_interface()
tl.play()


def run(updates):
    for _ in range(updates):
        app.update()
        rclpy.spin_once(node, timeout_sec=0)


run(600)  # 6 s of sim: the robot settles (no ROS stack: the arm rests where the firmware leaves it), cameras render
results = {}
for frame, (topic, offset, tilt) in CAMERAS.items():  # one board at a time: neither shows in the other camera
    if frame + '_info' not in got:
        results[frame] = None
        continue
    root, T_board, square = place_board(frame, offset, tilt, got[frame + '_info'].k[0])
    run(100)  # the board renders; then a fresh frame
    got.pop(frame, None)
    run(100)
    results[frame] = (got.get(frame), got[frame + '_info'], T_board, square, world(prim_named(frame)))
    stage.GetPrimAtPath(root).SetActive(False)

ok = True
for frame, (topic, _, _) in CAMERAS.items():
    r = results.get(frame)
    if not r or r[0] is None:
        print(f'{topic}: no image')
        ok = False
        continue
    msg, info, T_board, square, T_cam = r
    obj = np.array([[i * square, j * square, 0, 1] for j in range(PATTERN[1]) for i in range(PATTERN[0])]).T
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    found, corners = cv2.findChessboardCorners(gray, PATTERN)
    out = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    K = np.array(info.k).reshape(3, 3)
    P = (np.linalg.inv(T_cam) @ T_board @ obj)[:3].T
    uv = (K @ P.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    for p in uv:
        cv2.drawMarker(out, tuple(int(v) for v in p), (0, 0, 255), cv2.MARKER_CROSS, 8)
    if not found:
        print(f'{topic}: board not found (expected corners drawn in red)')
        ok = False
    else:
        c = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), (3, 40, 0.01)).reshape(-1, 2)
        if np.linalg.norm(c[0] - uv[0]) > np.linalg.norm(c[-1] - uv[0]):
            c = c[::-1]
        d = c - uv
        cv2.drawChessboardCorners(out, PATTERN, c.reshape(-1, 1, 2).astype(np.float32), True)
        print(f'{topic}: corners - projection: mean {d.mean(0).round(2)} px, rms {np.sqrt((d ** 2).sum(1).mean()):.2f} '
              f'px ({square * 1e3:.0f} mm squares); K fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}; '
              f'encoding {msg.encoding}')
        ok &= bool(np.sqrt((d ** 2).sum(1).mean()) < 2.0)
    cv2.imwrite(f'/tmp/camera_board_{frame.split("_optical")[0]}.png', out)
print('camera check ' + ('ok' if ok else 'FAILED'))
tl.stop()
node.destroy_node()
app.close()
