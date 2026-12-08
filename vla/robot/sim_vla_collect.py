"""sim_vla_collect.py : record the sim SmolVLA approach dataset (team 1_raw format) with Isaac Sim standalone.

No ROS, no virtual OpenCR: N copies of the maze + robot in one stage, the script drives the arm joints itself
(teacher from sim_vla_plan.py) and reads the wrist D435 through a Replicator annotator.
One round = every env runs one plan episode: Stop -> place robot, boxes and objects in USD -> Play -> settle -> teacher.
Recorded as the real teleop recorder does: 10 Hz ticks, each with the newest image (0-33 ms old, a 30 fps camera read
at 10 Hz), the joints of the tick (physics-step log) and the command of the tick; the arm follows the command --delay
late (the follower's lag). Saved in the encoder frame (true = enc + sag(enc), the deployed robot runs sag_fit:=false)
with the sim's true angles alongside (state_true, action_true).
image = render (DLAA) -> depth-of-field blur -> D435 white balance + auto exposure (waffle.sensors expose()) -> tone ->
sensor noise (waffle.sensors look.py, the prim's optics:defocus / ros:tone / noise:rgb) -> JPEG q90 -> q95 (teleop path).
The carpet and arm-plastic tweaks (--floor, --floor-scale, --arm-rough) match the real frames (2026-12-08 smoke).

  python3 sim_vla_plan.py --n 1500 --seed 4 --jobs 16 --out ~/autobot_data/sim_vla_v4/plan.json
  ~/IsaacSim_venv/bin/python sim_vla_collect.py --plan ~/autobot_data/sim_vla_v4/plan.json --out ~/autobot_data/sim_vla_v4/1_raw
  (--gui to watch env 0, --only 0,1 to run some episodes, --envs 8)
Finished episodes are skipped on a rerun (meta.json exists).

Policy evaluation (same scenes, the trained SmolVLA drives the arm instead of the teacher):
  ~/IsaacSim_venv/bin/python sim_vla_collect.py --plan ~/autobot_data/sim_vla_v1/eval_placements.json \
      --ckpt <.../pretrained_model> --out ~/autobot_data/sim_vla_v1/eval/<name> --envs 4
policy_server.py runs in vla/.venv; every --exec-steps frames the latest image and joints go in and the next actions
of the chunk come back (10 Hz, linear in between, as the robot's controller). The episode ends when the actions stay
still for 0.5 s (the handoff pause) or at --max-t. Each executed part of a chunk goes through the robot's adapter
(adapter.py v0.3 'approach': steps clipped to 0.1 rad and joints to their limits, a chunk that would put the arm
into the floor or the chassis is rejected), and a rejected chunk ends the episode as vla_run.py does on the robot. Success: the target is between the open pads (pad band overlap and gap as in the
planner) and moved < 10 mm.
"""
import argparse, json, math, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_vla_plan as P

SIM = os.path.abspath(os.path.join(HERE, '..', '..', 'sim'))
ASSETS = f'{SIM}/assets'
SP = 6.0                       # metres between envs (the maze walls hide the neighbours)
DT = 0.1                       # one app update = one 10 Hz frame (20 physics steps at 200 Hz)
SETTLE = 0.5                   # s at the start pose before the teacher starts (objects settle, auto exposure locks)
TAIL = 1.5                     # s recorded after the teacher ends (still_span keeps 0.5 s of it)
# The rgb annotator returns the render of LAG updates earlier (RTX frames in flight): with joint1 moved 0.6 rad at
# once the image changed only on the 3rd update (lag probe, 2026-12-06). So the image read at update k belongs to the
# state of update k - LAG.
LAG = 2
CAM = 'Geometry/base_footprint/link2/link3/link4/link5/camera_color_optical_frame/d435'
POOL_NAMES = list(P.A) + list(P.DISTRACT)
AE_TAU_S, AE_K_RANGE = 0.2, (0.25, 8.0)   # = sim/exts/waffle.sensors
import importlib.util as _iu                # waffle.sensors look.py without its Kit extension package
_spec = _iu.spec_from_file_location('waffle_look', f'{SIM}/exts/waffle.sensors/waffle/sensors/look.py')
LOOK = _iu.module_from_spec(_spec); _spec.loader.exec_module(LOOK)


def stage_text(n):
    """scene.usda + n envs: robot (sensors off, wheels braked, stiff arm drives), maze, bins, 3 boxes, a pool of trash"""
    L = [f'#usda 1.0\n(\n    defaultPrim = "World"\n    metersPerUnit = 1\n    upAxis = "Z"\n    subLayers = [@{SIM}/scene.usda@]\n)\n\nover "World"\n{{']
    for name in ['coke_0', 'carton', 'bottle_01', 'bottle_nolabel', 'coke_5']:      # the scene's own trash
        L.append(f'    over "{name}" (\n        active = false\n    )\n    {{\n    }}')
    drives = ''.join(f'''
            over "joint{j}"
            {{
                float drive:angular:physics:stiffness = 2000
                float drive:angular:physics:damping = 100
            }}''' for j in range(1, 5))
    L.append(f'''    over "Robot"
    {{
        over "Geometry"
        {{
            over "base_footprint"
            {{
                over "base_scan"
                {{
                    over "lidar" (
                        active = false
                    )
                    {{
                    }}
                }}
                over "pi_camera_optical_frame"
                {{
                    over "pi_camera" (
                        active = false
                    )
                    {{
                    }}
                }}
            }}
        }}
        over "Physics"
        {{
            over "wheel_left_joint"
            {{
                float drive:angular:physics:damping = 1000
            }}
            over "wheel_right_joint"
            {{
                float drive:angular:physics:damping = 1000
            }}{drives}
        }}
    }}''')
    for i in range(n):
        ind = '    ' if i == 0 else '        '
        blk = []
        if i:
            ox, oy = (i % 4) * SP, (i // 4) * SP
            L.append(f'    def Xform "env_{i}"\n    {{\n        double3 xformOp:translate = ({ox}, {oy}, 0)\n        uniform token[] xformOpOrder = ["xformOp:translate"]')
            for c in ['Robot', 'small_maze', 'bin_can', 'bin_pet', 'bin_paper']:
                blk.append(f'{ind}def "{c}" (\n{ind}    prepend references = </World/{c}>\n{ind})\n{ind}{{\n{ind}}}')
        for k in range(1, 4):
            head = f'{ind}over "box_0{k}" (\n{ind}    active = true\n{ind})' if i == 0 else \
                   f'{ind}def "box_0{k}" (\n{ind}    prepend references = </World/box_0{k}>\n{ind}    active = true\n{ind})'
            blk.append(f'{head}\n{ind}{{\n{ind}}}')
        for k, name in enumerate(POOL_NAMES):
            for c in range(P.POOL):
                usd = (P.A.get(name) or P.DISTRACT[name])[1]
                blk.append(f'{ind}def "pool_{name}_{c}" (\n{ind}    prepend payload = @{ASSETS}/{usd}@\n{ind})\n{ind}{{\n'
                           f'{ind}    bool physics:kinematicEnabled = 1\n'
                           f'{ind}    double3 xformOp:translate = ({-0.6 - 0.15 * k:.2f}, {-0.6 - 0.15 * c:.2f}, 0.2)\n'
                           f'{ind}    quatf xformOp:orient = (1, 0, 0, 0)\n'
                           f'{ind}    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]\n{ind}}}')
        L += blk
        if i:
            L.append('    }')
    L.append('}\n')
    return '\n'.join(L)


def expose(pixels, gain, target, k_prev, period=DT):
    """waffle.sensors Camera.expose(): white balance, then one brightness factor easing toward target / mean luma"""
    base = pixels.astype(np.float32) * (gain / gain[1])
    small = base[::4, ::4]
    luma = small @ np.array([0.299, 0.587, 0.114], np.float32)
    # meter on the neutral pixels (floor, gripper): a big saturated object (a lying red can fills 30 % of the frame)
    # otherwise pulls the whole frame up and the floor goes white (sim 162 vs real 124, 2026-12-08). The real D435
    # leaves such a frame darker and the floor where it was.
    hi, lo = small.max(2), small.min(2)
    neutral = (hi - lo) < 0.24 * np.maximum(hi, 1.0)
    mean = float(luma[neutral].mean() if neutral.mean() > 0.2 else luma.mean())
    want = target / max(mean, 1.0)
    k = want if k_prev is None else k_prev + (1.0 - math.exp(-period / AE_TAU_S)) * (want - k_prev)
    k = min(max(k, AE_K_RANGE[0]), AE_K_RANGE[1])
    return np.clip(base * k, 0, 255).astype(np.uint8), k


def bayer_noise(rgb, read, shot, rng):
    """sensor noise as the real D435 gets it: on the RGGB mosaic (one colour per photosite), then demosaiced, so the
    colour noise comes in 2-3 px blobs that survive the 4:2:0 JPEG (per-pixel RGB noise is averaged away there:
    floor colour speckle 0.61 vs real 0.75, Bayer 0.75; 2026-12-08)"""
    import cv2
    x = rgb.astype(np.float32); m = np.empty(x.shape[:2], np.float32)
    m[0::2, 0::2] = x[0::2, 0::2, 0]; m[0::2, 1::2] = x[0::2, 1::2, 1]; m[1::2, 0::2] = x[1::2, 0::2, 1]; m[1::2, 1::2] = x[1::2, 1::2, 2]
    m = np.clip(m + rng.standard_normal(m.shape, dtype=np.float32) * np.sqrt(read ** 2 + shot * m), 0, 255).astype(np.uint8)
    return cv2.cvtColor(m, cv2.COLOR_BayerBG2RGB)       # R at (0, 0): OpenCV calls this BG (checked on a pure red mosaic)


def xyzw_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_angle(a, b):
    """angle (deg) between two unit quaternions given as (x, y, z, w) or (w, x, y, z) alike"""
    return math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(a, b))))))


def teacher_frames(e):
    """recorded 10 Hz frames of a teacher episode, as the real recorder makes them: at each tick the newest camera
    image, 0-33 ms old (a 30 fps camera read at 10 Hz), with the joints and the leader command of the tick itself.
    Images come from the 10 Hz renders (shown time s); the tick is s + age, the joints are read off the physics-step
    log there and the command is the teacher's at the tick. Returns (tick t, true joints, true command, image time, jpgs)."""
    L = np.array([x[0] for x in e['log']]); Q = np.array([x[1] for x in e['log']])
    rng = np.random.default_rng(int(e['ep']['ep']) * 97 + 3)
    out = []
    for s in sorted(e['img']):
        t = s + rng.uniform(0.0, 1.0 / 30)
        if t > L[-1]:
            break
        out.append((t, [np.interp(t, L, Q[:, j]) for j in range(4)], e['sp'](min(max(t, 0.0), e['ep']['T'])), s, e['img'][s]))
    return (np.array([o[0] for o in out]), np.array([o[1] for o in out]), np.array([o[2] for o in out]),
            np.array([o[3] for o in out]), [o[4] for o in out])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--plan', required=True)
    ap.add_argument('--out', required=True, help='1_raw folder (episodes/ep_NNNNN inside)')
    ap.add_argument('--envs', type=int, default=8)
    ap.add_argument('--only', help='comma-separated plan episode numbers')
    ap.add_argument('--gui', action='store_true', help='window on env 0, real time')
    ap.add_argument('--light', type=float, default=0.05, help='dome light intensity jitter per round (+-)')
    ap.add_argument('--exposure', type=float, default=0.025, help='D435 colour exposure for the motion blur (s, 0 = off)')
    ap.add_argument('--ckpt', help='evaluate this SmolVLA checkpoint instead of recording the teacher')
    ap.add_argument('--exec-steps', type=int, default=10, help='policy: actions run from each chunk before the next query')
    ap.add_argument('--max-t', type=float, default=10.0, help='policy: episode time limit (s)')
    ap.add_argument('--port', type=int, default=7788)
    ap.add_argument('--max-eps', type=int, default=0, help='record at most this many (0 = all): RTX runs out of resource '
                    'descriptors after ~33 rounds in one process (2026-12-08), so long runs go in chunks of fresh processes')
    ap.add_argument('--delay', default='0.0,0.12',
                    help='teacher: command delay range (s), drawn per episode: the arm follows the recorded action this much '
                         'later, as the real follower does the leader. The stiff drive adds 0.050 s (smoke 2026-12-08), so the '
                         'state trails the action 0.05-0.17 s (real grid 0/1/2 7/75/18 %%, combo 0/57/43 %%)')
    ap.add_argument('--aa', type=int, default=4, help='/rtx/post/aa/op: 4 = DLAA (native resolution), 3 = DLSS (the Kit '
                    'default: upscaled from a lower resolution, smears the carpet speckle)')
    ap.add_argument('--floor', default='0.03,0.85', help='carpet OmniPBR albedo_add,albedo_brightness (scene.usda 0.133,0.62 '
                    'lifts the dark speckle to grey; 0.03,0.85 keeps the mean with 1.4 x the contrast, as the real carpet)')
    ap.add_argument('--floor-scale', type=float, default=100.0, help='carpet texture_scale (scene.usda 37.5 = a 1.33 m tile on '
                    'the 50 m plane: the speckle comes out 3-4 x the real carpet\'s near the floor; 100 = a 0.5 m tile)')
    ap.add_argument('--wb', default='1.02,1,1.015', help='R,G,B factors on the camera prim ros:rgb_gain (white balance). 1.03,1,1.02 '
                    'takes the floor from a* -1.6 (greenish) to -0.2 (real -0.1)')
    ap.add_argument('--carton', default='chocoemon=1.4,0.04', help='asset=scale,bias;... for the carton basecolor textures '
                    '(asset 1.8,0). A bias adds white: saturation drops at the same brightness. chocoemon 1.4,0.04 matches the '
                    'real red top (chroma 44 vs 58 at 1.8); matchaemon stays 1.8 (picked by eye, 2026-12-09); "" keeps all')
    ap.add_argument('--can-red', default='0.42,0.01/0.012/0.008', help='scale,biasR/biasG/biasB applied in linear light to the red print of the coke '
                    'texture only (white print kept), written as a texture copy next to the output. Default: close-up red L 35, chroma 68 '
                    '(real 37, 61; asset 46, 88; 2026-12-09 picked by eye)')
    ap.add_argument('--can-label', default='0.3,0.7,0.7', help='metallic_scale,roughness_scale,clearcoat,basecolor_scale,basecolor_bias (one value or R/G/B) of the coke label '
                    '(asset 0.5,0.5,1: the red print shines like red chrome, chroma 1.5-2.4 x the real can); "" keeps the asset')
    ap.add_argument('--bayer', type=int, default=1, help='1: sensor noise on the Bayer mosaic + demosaic (real colour blobs); '
                    '0: per-pixel RGB noise (look.py)')
    ap.add_argument('--arm-rough', type=float, default=0.9, help='roughness of the black arm / gripper plastics (materials.usda '
                    'rmx_frame, rmx_servo, rmx_printed 0.55: the sheen mirrors the bright HDRI, so the gripper comes out grey; '
                    'the real one is black in the frames); < 0 keeps the asset')
    ap.add_argument('--defocus', default='0.15,0.35', help='k,base: blur px per diopter and everywhere (camera prim '
                    'optics:defocus k 0.4 blurs a 10 cm object by 3 px, the real end frames read the print on the can). base 0.35 '
                    'with the Bayer demosaic: floor speckle contrast 8.0 and grain 2 px (real 8.4, 2 px; 0 gave 13 and 1 px)')
    ap.add_argument('--jpeg', default='90,95',
                    help='JPEG qualities applied in turn: 90,95 = the teleop path (armcam MJPEG q90, armdash saves q95, '
                         '2026-12-08); "camera" = the camera prim ros:jpeg_quality (the ROS compressed topic, q60, v1-v2)')
    ap.add_argument('--stop-range', type=float, default=0.0,
                    help='policy: handoff when commands and joints stayed within this range (rad) for 1 s (0 = still steps < 0.005 for 0.5 s)')
    ap.add_argument('--smooth', type=int, default=0,
                    help='policy: moving average of this many steps along each chunk before the adapter (0 = off); '
                         'flow-matching chunks carry step-to-step noise of a few 0.01 rad')
    ap.add_argument('--sync-obs', action='store_true',
                    help='policy: pair the image with the joints of the moment it shows (LAG frames back) and skip the '
                         'chunk steps already past, as in the training data (default: newest image + current joints)')
    a = ap.parse_args()
    d = json.load(open(os.path.expanduser(a.plan)))
    plan = d.get('episodes') or d['placements']
    out = os.path.join(os.path.expanduser(a.out), 'episodes')
    os.makedirs(out, exist_ok=True)
    todo = [e for e in plan if (a.only is None or e['ep'] in {int(x) for x in a.only.split(',')})
            and not os.path.exists(f'{out}/ep_{e["ep"]:05d}/meta.json')]
    import shutil
    for e in todo:                                # cut short last time (no meta.json): start clean, no stale frames
        shutil.rmtree(f'{out}/ep_{e["ep"]:05d}', ignore_errors=True)
    if a.max_eps:
        todo = todo[:a.max_eps]
    print(f'{len(todo)} episodes to record ({len(plan)} in the plan)', flush=True)
    if not todo:
        return
    N = min(a.envs, len(todo))
    stage_path = os.path.join(os.path.dirname(out), f'stage_{N}.usda')
    open(stage_path, 'w').write(stage_text(N))

    conn = None
    if a.ckpt:                                  # the policy server in vla/.venv (lerobot), started before Isaac takes the GPU
        import subprocess
        from multiprocessing.connection import Client
        srv = subprocess.Popen([os.path.join(HERE, '..', '.venv', 'bin', 'python'), os.path.join(HERE, 'policy_server.py'),
                                '--ckpt', os.path.expanduser(a.ckpt), '--port', str(a.port)], stdout=subprocess.PIPE, text=True,
                               env={k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'AMENT_PREFIX_PATH')})
        for line in srv.stdout:
            if 'SERVER READY' in line:
                break
        else:
            sys.exit('policy server did not start')
        conn = Client(('127.0.0.1', a.port), authkey=b'autobot')
        planner = P.Planner()
        import adapter
        adapter.use_profile('', 'approach')

    from isaacsim import SimulationApp
    # The render views are rebuilt on every timeline Stop (each round) and that sometimes hangs (9-33 rounds of real
    # episodes, 2026-12-08; RTX 'Out of resource descriptors'). Larger descriptor pools (NVIDIA forum workaround) made it
    # hang every 3-10 rounds on the 8 GB laptop GPU, so the defaults stay; long runs go in --max-eps chunks with a watchdog.
    app = SimulationApp({'headless': not a.gui, **({'width': 1280, 'height': 720} if a.gui else {'disable_viewport_updates': True})})
    import cv2, carb
    import omni.usd, omni.timeline, omni.physx, omni.replicator.core as rep
    import omni.physics.tensors as tensors
    from pxr import Gf, UsdGeom, UsdLux
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager
    ctx = omni.usd.get_context(); ctx.open_stage(stage_path)
    while ctx.get_stage_loading_status()[2]:
        app.update()
    st = ctx.get_stage()
    if a.arm_rough >= 0:       # in memory only: the asset file stays as it is
        from pxr import Sdf
        mat = Sdf.Layer.FindOrOpen(f'{SIM}/waffle/payloads/materials.usda')
        for m in ('rmx_frame', 'rmx_servo', 'rmx_printed', 'light_black'):
            mat.GetAttributeAtPath(f'/Materials/{m}.inputs:roughness').default = a.arm_rough
        print('arm roughness', [mat.GetAttributeAtPath(f'/Materials/{m}.inputs:roughness').default for m in ('rmx_frame', 'rmx_printed')], flush=True)
    red_tex = None
    if a.can_red:              # texture copy: the red print darker and duller, the white print as it was
        import cv2 as _cv
        rs_, rb_ = a.can_red.split(',')
        rs_, rb_ = float(rs_), [float(x) for x in rb_.split('/')]
        red_tex = os.path.join(os.path.dirname(out), 'coke_basecolor_red%s.png' % a.can_red.replace('/', '_').replace(',', '_'))
        if not os.path.exists(red_tex):
            t = _cv.imread(f'{ASSETS}/texture/coke/coke_basecolor.png')[..., ::-1].astype(np.float32) / 255
            lin = np.where(t <= 0.04045, t / 12.92, ((t + 0.055) / 1.055) ** 2.4)
            hi, lo = t.max(2), t.min(2)
            w = np.clip(((hi - lo) / np.maximum(hi, 1e-3) - 0.4) / 0.3, 0, 1) * (t[..., 0] >= hi - 1e-6)   # saturated, red-led
            new = lin * rs_ + np.array(rb_, np.float32)
            lin = lin * (1 - w[..., None]) + new * w[..., None]
            srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * np.clip(lin, 0, None) ** (1 / 2.4) - 0.055)
            _cv.imwrite(red_tex, (np.clip(srgb, 0, 1) * 255 + 0.5).astype(np.uint8)[..., ::-1])
    if a.can_label or red_tex:  # in memory only, every coke asset that has the label material
        from pxr import Sdf
        vals = (a.can_label or '0.5,0.5,1').split(',')
        ms, rs, cc, bs = (list(map(float, vals[:4])) + [1.0])[:4]
        bb = [float(x) for x in vals[4].split('/')] if len(vals) > 4 else [0.0]
        bb = bb * 3 if len(bb) == 1 else bb                # one bias, or R/G/B
        for k in range(6):
            lay = Sdf.Layer.FindOrOpen(f'{ASSETS}/coke/coke_{k}.usda')
            for name, v in (('metallic', ms), ('roughness', rs)):
                at = lay.GetAttributeAtPath(f'/coke/Looks/label/{name}.inputs:scale')
                if at:
                    at.default = Gf.Vec4f(v, v, v, 1)
            bc = lay.GetPrimAtPath('/coke/Looks/label/basecolor')
            if bc and red_tex:
                bc.attributes['inputs:file'].default = Sdf.AssetPath(red_tex)
            if bc:
                spec = bc.attributes.get('inputs:scale') or Sdf.AttributeSpec(bc, 'inputs:scale', Sdf.ValueTypeNames.Float4)
                spec.default = Gf.Vec4f(bs, bs, bs, 1)
                spec = bc.attributes.get('inputs:bias') or Sdf.AttributeSpec(bc, 'inputs:bias', Sdf.ValueTypeNames.Float4)
                spec.default = Gf.Vec4f(bb[0], bb[1], bb[2], 0)
            at = lay.GetAttributeAtPath('/coke/Looks/label/surface.inputs:clearcoat')
            if at:
                at.default = cc
    for item in filter(None, a.carton.split(';')):   # in memory only
        from pxr import Sdf
        f, val = item.split('=')
        if True:
            lay = Sdf.Layer.FindOrOpen(f'{ASSETS}/{f}/carton.usda')
            sc, bi = map(float, val.split(','))
            lay.GetAttributeAtPath('/Carton/Looks/carton/basecolor.inputs:scale').default = Gf.Vec4f(sc, sc, sc, 1)
            sh = lay.GetPrimAtPath('/Carton/Looks/carton/basecolor')
            spec = sh.attributes.get('inputs:bias') or Sdf.AttributeSpec(sh, 'inputs:bias', Sdf.ValueTypeNames.Float4)
            spec.default = Gf.Vec4f(bi, bi, bi, 0)
    # one update = DT of physics: without this physics caps an update at 1/30 s (6 steps) and the frames come 30 ms apart
    settings = carb.settings.get_settings()
    settings.set_int('/persistent/simulation/minFrameRate', 1)
    RenderingManager.set_dt(DT); SimulationManager.enable_fabric(True)
    if a.exposure > 0:          # = sim/run_virtual.py motion blur, matched to the real D435 (fraction counts updates)
        settings.set_bool('/omni/replicator/captureMotionBlur', True)
        settings.set_bool('/rtx/post/motionblur/enabled', True)
        # x2 here (run_virtual uses x5.2 at 0.01 s updates): at 0.1 s updates x5.2 smeared the floor at any motion,
        # x2 follows the real blur-vs-speed curve (floor gradient anisotropy 0.30 -> 0.46 over 3-60 deg/s, real 0.30 -> 0.53)
        settings.set_float('/rtx/post/motionblur/exposureFraction', a.exposure / DT * 2.0)
        settings.set_float('/rtx/post/motionblur/maxBlurDiameterFraction', 0.05)
        settings.set_int('/rtx/post/motionblur/numSamples', 16)
    roots = ['/World'] + [f'/World/env_{i}' for i in range(1, N)]
    cam = st.GetPrimAtPath(f'/World/Robot/{CAM}')
    gain = np.array(cam.GetAttribute('ros:rgb_gain').Get(), np.float32) * np.array([float(v) for v in a.wb.split(',')], np.float32)
    ae_target = float(cam.GetAttribute('ros:ae_target').Get())
    jpeg_qs = [int(cam.GetAttribute('ros:jpeg_quality').Get())] if a.jpeg == 'camera' else [int(q) for q in a.jpeg.split(',')]
    w, h = cam.GetAttribute('ros:resolution').Get()
    look = LOOK.params_of(cam)
    if 'defocus' in look:
        k, base = map(float, a.defocus.split(','))
        look['defocus'] = (k, look['defocus'][1], base)
    settings.set_int('/rtx/post/aa/op', a.aa)
    print('rtx aa', settings.get('/rtx/post/aa/op'), 'descriptors', settings.get('/rtx/descriptorSets'), settings.get('/rtx/reservedDescriptors'), flush=True)
    floor = st.GetPrimAtPath('/World/Environment/GroundPlane/class_room_floor/Shader')
    for k, v in zip(('albedo_add', 'albedo_brightness'), map(float, a.floor.split(','))):
        floor.GetAttribute(f'inputs:{k}').Set(v)
    floor.GetAttribute('inputs:texture_scale').Set(Gf.Vec2f(a.floor_scale, a.floor_scale))
    anns, deps = [], []
    for r in roots:
        rp = rep.create.render_product(f'{r}/Robot/{CAM}', (int(w), int(h)))
        an = rep.AnnotatorRegistry.get_annotator('rgb'); an.attach(rp); anns.append(an)
        dp = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane'); dp.attach(rp); deps.append(dp)
    print('camera look', look, flush=True)
    look_pre = {k: v for k, v in look.items() if not (a.bayer and k == 'noise')}   # noise added on the mosaic instead
    from concurrent.futures import ThreadPoolExecutor
    pool = ThreadPoolExecutor(max_workers=N)                  # OpenCV and numpy release the GIL: envs in parallel

    def camera(e):
        """this env's newest render -> look (blur, exposure, shading, noise) -> JPEG bytes, or None"""
        img = np.asarray(anns[e['i']].get_data())
        if img.size == 0:
            return None
        def exposed(x):
            out, e['ae'] = expose(x, gain, ae_target, e['ae'])
            return out
        pix = LOOK.look(np.ascontiguousarray(img[..., :3]), np.asarray(deps[e['i']].get_data()), look_pre, e['rng'], exposed)
        if a.bayer and 'noise' in look:
            pix = bayer_noise(pix, *look['noise'], e['rng'])
        bgr = cv2.cvtColor(pix, cv2.COLOR_RGB2BGR)
        for k, q in enumerate(jpeg_qs):
            buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, q])[1]
            if k < len(jpeg_qs) - 1:
                bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        return buf
    dome = next(UsdLux.DomeLight(p) for p in st.Traverse() if p.IsA(UsdLux.DomeLight))
    dome_i0 = dome.GetIntensityAttr().Get()
    if a.gui:
        from omni.kit.viewport.utility import get_active_viewport
        vc = UsdGeom.Camera.Define(st, '/World/watch'); vc.CreateFocalLengthAttr(14.0)
        vc.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))                # default near clip is 1 m
        get_active_viewport().camera_path = '/World/watch'
    tl = omni.timeline.get_timeline_interface()
    rng = np.random.default_rng(int(plan[0].get('ep', 0)) + 12345)

    def set_pose(prim, pos, quat):
        prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*map(float, pos)))
        prim.GetAttribute('xformOp:orient').Set(Gf.Quatf(float(quat[0]), Gf.Vec3f(*map(float, quat[1:]))))

    def place(i, ep):
        """USD edits while stopped: robot pose and joints, boxes, target and distractors from the pool"""
        r = roots[i]
        x, y, hd = ep['robot']
        set_pose(st.GetPrimAtPath(f'{r}/Robot'), (x, y, 0), (math.cos(hd / 2), 0, 0, math.sin(hd / 2)))
        q0 = np.degrees(P.spline(ep)(0.0) if ('knots' in ep or 'segs' in ep) else P.READY)
        for j in range(4):
            jp = st.GetPrimAtPath(f'{r}/Robot/Physics/joint{j + 1}')
            jp.GetAttribute('state:angular:physics:position').Set(float(q0[j]))
            jp.GetAttribute('drive:angular:physics:targetPosition').Set(float(q0[j]))
        for g in ('gripper_left_joint', 'gripper_right_joint'):
            jp = st.GetPrimAtPath(f'{r}/Robot/Physics/{g}')
            jp.GetAttribute('state:linear:physics:position').Set(P.GRIP_OPEN)
            jp.GetAttribute('drive:linear:physics:targetPosition').Set(P.GRIP_OPEN)
        for k, (bx, by, yaw) in enumerate(ep['boxes']):
            b = st.GetPrimAtPath(f'{r}/box_0{k + 1}')
            b.GetAttribute('xformOp:translate').Set(Gf.Vec3d(bx, by, 0.1025))
            b.GetAttribute('xformOp:rotateXYZ').Set(Gf.Vec3f(0, 90, math.degrees(yaw)))
        used = {}
        items = [(ep['name'], ep['target_world'], ep['target_quat_world'])] + [(d['name'], d['pos'], d['quat']) for d in ep.get('others', [])] \
            + [(d['name'], d['pos'], d['quat']) for d in ep['distractors']]
        for name, pos, quat in items:
            c = used.get(name, 0); used[name] = c + 1
            pp = st.GetPrimAtPath(f'{r}/pool_{name}_{c}')
            set_pose(pp, pos, quat); pp.GetAttribute('physics:kinematicEnabled').Set(False)
        for k, name in enumerate(POOL_NAMES):                       # the rest back to the parking row, kinematic
            for c in range(used.get(name, 0), P.POOL):
                pp = st.GetPrimAtPath(f'{r}/pool_{name}_{c}')
                set_pose(pp, (-0.6 - 0.15 * k, -0.6 - 0.15 * c, 0.2), (1, 0, 0, 0)); pp.GetAttribute('physics:kinematicEnabled').Set(True)
        return f'{r}/pool_{ep["name"]}_0'

    state = {'t': 0.0, 'run': []}

    def on_step(dt):
        """before each 200 Hz physics step: every env's arm target from its teacher spline"""
        t = state['t']; state['t'] = t + dt
        for e in state['run']:
            if e['view'] is None:
                continue
            tt = t - SETTLE
            if conn:                                               # policy: linear from the last target to the next action
                t0, a0, a1 = e['seg']
                e['targets'][0, e['arm']] = a0 + min(max((tt - t0) / DT, 0.0), 1.0) * (a1 - a0)
            else:                                                  # teacher, delay s late (the follower's lag)
                e['targets'][0, e['arm']] = e['sp'](min(max(tt - e['delay'], 0.0), e['ep']['T']))
                e['log'].append((tt, np.array(e['view'].get_dof_positions())[0, e['arm']]))   # joints at this step
            e['view'].set_dof_position_targets(e['targets'], e['one'])

    sub = omni.physx.get_physx_interface().subscribe_physics_step_events(on_step)
    t_all, n_ok, n_done = time.monotonic(), 0, 0
    for r0 in range(0, len(todo), N):
        batch = todo[r0:r0 + N]
        tl.stop(); app.update()
        dome.GetIntensityAttr().Set(float(dome_i0 * (1 + rng.uniform(-a.light, a.light))))
        state['run'] = [dict(ep=ep, target=place(i, ep), sp=P.spline(ep) if ('knots' in ep or 'segs' in ep) else None, view=None, frames=[], img={},
                             ae=None, i=i, queue=[], seg=(0.0, P.READY, P.READY), rejected=None, log=[],
                             delay=float(np.random.default_rng(int(ep['ep']) * 31 + 5).uniform(*map(float, a.delay.split(',')))),
                             rng=np.random.default_rng(int(ep['ep']) * 7919 + 17)) for i, ep in enumerate(batch)]
        if a.gui:                                                  # watch env 0's target from the side, 45 cm away
            x, y, hd = batch[0]['robot']; tx, ty, _ = batch[0]['target_world']
            side = hd + math.pi / 2
            eye = Gf.Vec3d(tx + 0.4 * math.cos(side) - 0.15 * math.cos(hd), ty + 0.4 * math.sin(side) - 0.15 * math.sin(hd), 0.22)
            UsdGeom.Xformable(st.GetPrimAtPath('/World/watch')).ClearXformOpOrder()
            UsdGeom.Xformable(st.GetPrimAtPath('/World/watch')).AddTransformOp().Set(
                Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(tx, ty, 0.05), Gf.Vec3d(0, 0, 1)).GetInverse())
        state['t'] = 0.0
        tl.play(); app.update()                                       # first update builds the physics scene
        sim = tensors.create_simulation_view('numpy', ctx.get_stage_id())
        for e in state['run']:
            v = sim.create_articulation_view(f'{roots[e["i"]]}/Robot/Geometry/base_footprint')
            names = list(v.shared_metatype.dof_names)
            e['arm'] = np.array([names.index(j) for j in P.ARM])
            e['targets'] = np.array(v.get_dof_position_targets(), np.float32)
            for g in ('gripper_left_joint', 'gripper_right_joint'):
                e['targets'][0, names.index(g)] = P.GRIP_OPEN
            e['one'] = np.array([0], np.uint32)
            e['obj'] = sim.create_rigid_body_view(e['target'])
            e['view'] = v
        for e in state['run']:                                     # episode length: teacher plan, or until the policy stops
            e['T'] = e['ep']['T'] + TAIL if not conn else a.max_t
        w0 = time.monotonic()
        while state['t'] < max(e['T'] for e in state['run']) + SETTLE + LAG * DT - 1e-6:
            app.update()
            t = state['t']
            jpgs = dict(zip([e['i'] for e in state['run']], pool.map(camera, state['run'])))   # all envs at once
            for e in state['run']:
                ep = e['ep']
                tt = t - SETTLE
                if -DT - 1e-6 <= tt < -1e-6:                           # last settle frame: object and base reference
                    e['p0'] = np.array(e['obj'].get_transforms())[0]
                    e['b0'] = np.array(e['view'].get_root_transforms())[0]
                    e['obj_robot'] = (e['p0'][:3] - e['b0'][:3]) @ xyzw_R(e['b0'][3:])   # placement check
                jpg = jpgs[e['i']]
                if jpg is None:
                    print(f'env {e["i"]}: no image at t {t:.2f}', flush=True)
                    continue
                shown = round(tt - LAG * DT, 2)                        # the moment this image shows
                if -1e-6 <= shown <= e['T'] + 1e-6:
                    e['img'][shown] = jpg
                if -1e-6 <= tt <= e['T'] + 1e-6:
                    q = np.array(e['view'].get_dof_positions())[0, e['arm']]
                    if not conn:
                        act = e['sp'](min(tt, ep['T']))
                    else:                                          # policy: the newest image (as on the robot) and the joints
                        if not e['queue'] and e['rejected'] is None:
                            q_obs, skip = q, 0
                            if a.sync_obs:                         # the joints when this image was rendered
                                past = {f[0]: f[1] for f in e['frames']}
                                if round(tt - LAG * DT, 2) in past:
                                    q_obs, skip = past[round(tt - LAG * DT, 2)], LAG
                            r = conn.send(dict(jpg=jpg.tobytes(), state=np.asarray(q_obs, np.float32), task=ep['task'], seed=int(ep['ep']))) or conn.recv()
                            full = np.asarray(r['action'], float)
                            if a.smooth > 1:                       # centred moving average, edges padded with the end values
                                h = a.smooth // 2
                                pad = np.vstack([full[:1].repeat(h, 0), full, full[-1:].repeat(h, 0)])
                                full = np.stack([np.convolve(pad[:, j], np.ones(a.smooth) / a.smooth, 'valid')[:len(full)] for j in range(full.shape[1])], 1)
                            chunk = full[skip:skip + a.exec_steps]
                            cmd, ok, why, _ = adapter.adapt(chunk, q)
                            if ok:                                 # what the robot would get (speed / limit clipped)
                                e['queue'] = list(cmd)
                            else:                                  # the robot would not send it: stop here
                                e['rejected'], e['T'] = why[0], tt
                        act = e['queue'].pop(0) if e['queue'] else e['seg'][2]
                        e['seg'] = (tt, e['seg'][2], act)
                        if a.stop_range > 0:                       # settled: commands and joints inside a small box for 1 s
                            acts, qs = [f[2] for f in e['frames'][-10:]] + [act], [f[1] for f in e['frames'][-10:]] + [q]
                            if tt > 1.0 and len(acts) == 11 and max(np.ptp(acts, 0).max(), np.ptp(qs, 0).max()) < a.stop_range:
                                e['T'] = tt
                        else:
                            acts = [f[2] for f in e['frames'][-5:]] + [act]
                            if tt > 1.0 and len(acts) == 6 and np.abs(np.diff(acts, axis=0)).max() < 0.005:
                                e['T'] = tt                            # still for 0.5 s: the policy hands over here
                    e['frames'].append((round(tt, 2), q, act))
            if a.gui:
                ahead = state['t'] - (time.monotonic() - w0)
                if ahead > 0:
                    time.sleep(ahead)
        for e in state['run']:
            ep = e['ep']
            p1, b1 = np.array(e['obj'].get_transforms())[0], np.array(e['view'].get_root_transforms())[0]
            if conn:
                e['frames'] = [f + (e['img'][f[0]],) for f in e['frames'] if f[0] in e['img']]
                ts = np.array([f[0] for f in e['frames']], np.float32)
                S = np.array([f[1] for f in e['frames']], np.float32); Ac = np.array([f[2] for f in e['frames']], np.float32)
            else:                                                  # true angles here; the encoder frame at saving
                ts, S, Ac, cam_t, jpgs = teacher_frames(e)
            moved, turned = float(np.linalg.norm(p1[:3] - e['p0'][:3])), quat_angle(p1[3:], e['p0'][3:])
            base = float(np.linalg.norm(b1[:3] - e['b0'][:3]))
            err = float(np.abs(S[-1] - np.array(ep['q_end'])).max())
            if conn:                                               # is the target, where it is now, between the open pads?
                Rb = xyzw_R(b1[3:])
                o = P.Obj(ep['name'], (p1[:3] - b1[:3]) @ Rb, Rb.T @ xyzw_R(p1[3:]))
                between, width = planner.wrapped(S[-1].astype(float), o)   # in the pads (deeper is fine)
                # the target may slide or turn while the pads wrap it; an upright one must not fall over
                up0, up1 = xyzw_R(e['p0'][3:]) @ np.array([0.0, 0.0, 1.0]), xyzw_R(p1[3:]) @ np.array([0.0, 0.0, 1.0])
                tilt = float(np.degrees(np.arccos(np.clip(up0 @ up1, -1.0, 1.0))))
                ok = between and (ep['mode'] != 'up' or tilt < 30.0)
                # fingertip (end_effector) distance from the teacher's end pose: the lenient '1 cm' judgement
                eef_err = float(np.linalg.norm(planner.arm.fk(S[-1].astype(float))[:3, 3] - planner.arm.fk(np.array(ep['q_end']))[:3, 3]))
                lo, hi = 0, len(S)
            else:
                ok = moved < 0.005 and turned < 3.0 and base < 0.005 and err < 0.03
                Se, Ae = P.to_encoder(S), P.to_encoder(Ac)         # the deployed robot's frame (sag_fit:=false)
                assert np.abs(Se + P.sag(Se) - S).max() < 1e-5
                kr = np.random.default_rng(int(ep['ep']) * 53 + 1)  # still frames kept: real start median 1, end 5 (0-16)
                lo, hi = P.still_span(Ae, Se, keep_head=int(kr.integers(0, 2)), keep_tail=int(kr.integers(0, 10)))
            d = f'{out}/ep_{ep["ep"]:05d}'
            os.makedirs(f'{d}/rgb', exist_ok=True)
            if conn:
                for k, f in enumerate(e['frames'][lo:hi]):
                    open(f'{d}/rgb/{k:05d}.jpg', 'wb').write(f[3].tobytes())
                np.savez(f'{d}/data.npz', state=S[lo:hi], action=Ac[lo:hi], timestamp=ts[lo:hi] - ts[lo])
                timing = None
            else:
                for k, j in enumerate(jpgs[lo:hi]):
                    open(f'{d}/rgb/{k:05d}.jpg', 'wb').write(j.tobytes())
                f32 = lambda x: np.asarray(x[lo:hi], np.float32)
                np.savez(f'{d}/data.npz', state=f32(Se), action=f32(Ae), timestamp=f32(ts - ts[lo]), cam_t=f32(cam_t - ts[lo]),
                         state_true=f32(S), action_true=f32(Ac))
                dt, age = np.diff(ts[lo:hi]), (ts - cam_t)[lo:hi]
                timing = dict(dt_max=round(float(dt.max()), 4), frac_dt_long=round(float((dt > 0.15).mean()), 4),
                              frac_dt_short=round(float((dt < 0.05).mean()), 4), frac_same_image=0.0,
                              image_age_median=round(float(np.median(age)), 4), image_age_max=round(float(age.max()), 4))
            meta = dict(episode=ep['ep'], success=bool(ok), task=ep['task'], fps=float(1 / DT), frames=int(hi - lo),
                        joints=P.ARM, can_start=None, label=None, source='sim_policy' if conn else 'sim_teacher', raw_frames=len(ts),
                        skipped=0, timing=timing, follower_robot='sim',
                        sim=dict(object=ep['name'], cls=ep['cls'], mode=ep['mode'], target_robot=ep['target_robot'],
                                 kind=ep.get('kind'), scene=ep.get('scene'), others=ep.get('others'), delay_s=None if conn else round(e['delay'], 3),
                                 frame='encoder (sag_fit:=false); state_true / action_true = sim joint angles' if not conn else 'true',
                                 robot=ep['robot'], teacher=ep.get('info'), ckpt=a.ckpt, stopped_s=round(e['T'], 1) if conn else None, max_t=a.max_t if conn else None, obj_tilt_deg=round(tilt, 1) if conn else None,
                                 adapter_reject=e['rejected'], eef_err_mm=round(eef_err * 1000, 1) if conn else None,
                                 obj_moved_mm=round(moved * 1000, 1),
                                 obj_turned_deg=round(turned, 2), obj_robot_start=np.round(e['obj_robot'], 4).tolist(), base_moved_mm=round(base * 1000, 1), end_err_rad=round(err, 4),
                                 light=round(dome.GetIntensityAttr().Get() / dome_i0, 3)))
            json.dump(meta, open(f'{d}/meta.json', 'w'), indent=1)
            n_ok += ok; n_done += 1
            print(f'ep {ep["ep"]:5d} {ep["name"]:15s} {ep["mode"]:5s} {"OK  " if ok else "FAIL"} frames {hi - lo:3d}  '
                  f'place err {np.linalg.norm(e["obj_robot"] - ep["target_robot"]) * 1000:4.1f} mm  obj {moved * 1000:5.1f} mm {turned:4.1f} deg  base {base * 1000:4.1f} mm  end {err:.3f} rad', flush=True)
        for e in state['run']:
            e['view'] = None
        print(f'round {r0 // N + 1}/{math.ceil(len(todo) / N)}: {n_ok}/{n_done} ok, {time.monotonic() - t_all:.0f} s', flush=True)
    del sub                                                       # unsubscribe the physics step callback
    tl.stop(); app.update()
    print(f'DONE {n_ok}/{n_done} ok in {time.monotonic() - t_all:.0f} s', flush=True)
    while a.gui and app.is_running():                             # leave the window for the viewer to close
        app.update()
    app.close()


if __name__ == '__main__':
    main()
