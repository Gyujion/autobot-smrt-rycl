"""Headless (or windowed) run: enable the waffle.vopencr and waffle.sensors extensions, open a scene from sim/,
Play at real time. The extensions do the rest (virtual OpenCR on /tmp/vopencr; /scan and /camera/* on ROS). In the
GUI the same is: Window > Extensions > add the folder sim/exts/, enable "Waffle virtual OpenCR" and "Waffle sensor
drivers", open the scene, Play. Start Isaac from a shell that sourced ROS 2 Lyrical (rclpy for the sensors).

  source /opt/ros/lyrical/setup.bash
  ~/IsaacSim_venv/bin/python sim/run_virtual.py [scene] [--headless]
  # then, after the board boots, the SBC-side ROS stack on /tmp/vopencr (README: interface table)

  scene: a name in sim/ (on_the_box: default, the robot on a box with the wheels off the floor; scene: on the floor)
  or a .usda path.
  --shadow: digital shadow of the real robot instead (twin/README.md): no virtual OpenCR; waffle.shadow makes the
  asset follow the real /joint_states and /odom, the sensors publish under /twin. Start it in the real robot's ROS
  domain: source ~/autobot_env first.
  --carton X Y Z QW QX QY QZ: world pose written to /World/carton in USD before Play (no teleport while playing), and
  its live pose published on /sim/carton_pose (geometry_msgs/PoseStamped, world) for scripted demos
  (vla/robot/sim_teacher.py).
"""
import argparse
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('scene', nargs='?', default='on_the_box', help='name in sim/ (on_the_box, scene) or .usda path')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--fast', action='store_true',
                    help='no real-time cap: the robot side runs on /clock, so a run (data collection) can go faster')
parser.add_argument('--shadow', action='store_true', help='follow the real robot (waffle.shadow), sensors under /twin')
parser.add_argument('--command-delay', type=float, default=0.0, metavar='S',
                    help='servo setpoints applied this late (s): the Wi-Fi and Pi link of the real robot, ~0.025')
parser.add_argument('--sag', choices=['true', 'false'], default='true',
                    help='hidden arm sag like the real arm (joint2 0.0548, joint3 0.0513 rad per N m, pa09); '
                         'the bringup cancels it with sag_fit:=true, its default sag_fit:=false reports encoder '
                         'angles as on the robot')
parser.add_argument('--carton', type=float, nargs=7, metavar=('X', 'Y', 'Z', 'QW', 'QX', 'QY', 'QZ'),
                    help='carton world pose before Play; its live pose goes out on /sim/carton_pose')
parser.add_argument('--exposure', type=float, default=0.025, metavar='S',
                    help='camera motion blur over this shutter time (s), 0 = off; real D435 ~0.025 under room light')
args = parser.parse_args()
scene = Path(args.scene) if args.scene.endswith('.usda') else HERE / f'{args.scene}.usda'
if not scene.is_file():
    parser.error(f'no scene {scene}')

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless, 'disable_viewport_updates': args.headless})  # headless: only the sensors render
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

import carb.settings  # noqa: E402
settings = carb.settings.get_settings()
manager = omni.kit.app.get_app().get_extension_manager()
manager.add_path(str(HERE / 'exts'))
settings.set_float('/exts/waffle.vopencr/command_delay_s', args.command_delay)
settings.set_string('/exts/waffle.vopencr/arm_sag_rad_per_nm', '0.0548 0.0513' if args.sag == 'true' else '0 0')
if args.shadow:  # beside the real drivers in the real robot's domain: /twin/scan, /twin/camera/..., /twin/clock
    settings.set_string('/exts/waffle.sensors/namespace', '/twin')
for ext in ('waffle.shadow' if args.shadow else 'waffle.vopencr', 'waffle.sensors'):
    manager.set_extension_enabled_immediate(ext, True)
try:
    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError(f'cannot open {scene}')
    # Viewport clicks pass through the floor (session-only; Stage window selection still works).
    omni.usd.get_context().set_pickable('/World/Environment/GroundPlane', False)
    from isaacsim.core.rendering_manager import RenderingManager
    # One app update = 10 ms of physics (two 200 Hz steps, physxScene:timeStepsPerSecond), the period of the board
    # and of ros2_control. Everything robot-side runs on that physics time (/clock, use_sim_time), so a slow update
    # (GUI, cameras) slows the run down but does not change the robot's timing.
    if args.shadow:  # nothing to simulate (the real state is written in): physics and updates at 60 Hz, enough for
        # the 15 Hz camera and the 10 Hz LiDAR, a third of the 200 Hz cost of moving links into Fabric and the renderer
        from pxr import UsdPhysics
        stage = omni.usd.get_context().get_stage()
        physics = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene))
        physics.GetAttribute('physxScene:timeStepsPerSecond').Set(60)
        RenderingManager.set_dt(1.0 / 60)
    else:
        RenderingManager.set_dt(0.01)
    # FXAA (native resolution) instead of the Kit default DLSS, which renders lower and upscales: the far carpet speckle
    # came out smeared (sharpness 431 vs real 1410-1790, team teleop frames 2026-12-08). Not DLAA (4): with it the motion
    # blur below came out the same ~8 px at any speed over 60 px/s (2026-12-10)
    settings.set_int('/rtx/post/aa/op', 2)
    # Motion blur: the real D435 colour blurs by speed x exposure, 24.9 ms x px/s over 17k frames (teleop_twin bags
    # 2026-12-02) and 19-25 ms on the joint1 sine (capture_delay 2026-12-03); the render has none. RTX real-time blur
    # uses per-pixel motion vectors, so the gripper riding with the wrist camera stays sharp as on the robot.
    # exposureFraction counts render frames, one camera period (ros:rate 15 Hz, waffle.sensors), and the RTX kernel is
    # not a box shutter that long. Matched on the real capture_delay runs (joint1 sine over carpet, the same pose and
    # Gx/Gy estimator in the sim, 2026-12-10): box-equivalent blur at 100-150 / 150-200 / 200-250 px/s is real 6.2-8.4 /
    # 7.9-10.2 / 9.1-11.9 px, sim 6.7 / 7.4 / 7.7 at fraction 3.0 (0.025 s x 15 Hz x 8). It stops at ~7.8 px whatever the
    # fraction (2.0-3.5 tried), so blur over 250 px/s stays weaker than real.
    # 16 samples: 8 leaves a visible grain in fast blur.
    if args.exposure > 0:
        settings.set_bool('/omni/replicator/captureMotionBlur', True)
        settings.set_bool('/rtx/post/motionblur/enabled', True)
        settings.set_float('/rtx/post/motionblur/exposureFraction', args.exposure * 15 * 8)
        settings.set_float('/rtx/post/motionblur/maxBlurDiameterFraction', 0.2)  # a cap, never reached
        settings.set_int('/rtx/post/motionblur/numSamples', 16)
        if not args.headless:  # the camera render products keep the blur; the viewport (people watching) does not
            from omni.kit.viewport.utility import get_active_viewport
            from pxr import Sdf, Usd
            stage = omni.usd.get_context().get_stage()
            product = stage.GetPrimAtPath(get_active_viewport().render_product_path)
            if not product.IsValid():
                print('[run_virtual] no viewport render product yet: the viewport keeps the motion blur', flush=True)
            else:
                with Usd.EditContext(stage, stage.GetSessionLayer()):  # a product's USD setting overrides the carb one
                    product.AddAppliedSchema('OmniRtxPostMotionBlurAPI_1')
                    product.CreateAttribute('omni:rtx:post:motionblur:enabled', Sdf.ValueTypeNames.Bool).Set(False)
    # Physics writes poses to Fabric, which the renderer and the sensors read, instead of to USD: ~0.7 ms an update
    # less for the awake robot (USD prims keep their authored poses while playing)
    from isaacsim.core.simulation_manager import SimulationManager
    SimulationManager.enable_fabric(True)
    if not args.headless:
        # Viewport resolution: the window's size (Kit's default is a fixed 1280 x 720); looking through a robot camera
        # (a prim with ros:resolution: the D435, the Pi camera) it renders at that camera's resolution instead.
        # Render mode: a free camera (people watching) gets the cheaper RTX Real-Time instead of the scene's Real-Time
        # 2.0; a robot camera keeps the global mode, the one its ROS render products use, so the view matches the topic.
        from omni.kit.viewport.utility import get_active_viewport_window
        from pxr import Sdf, Usd
        window = get_active_viewport_window()
        viewed = [None]

        def fit_viewport(api, *_):
            if api.camera_path == viewed[0]:
                return  # a view change of the same camera (orbit, zoom)
            viewed[0] = api.camera_path
            stage = omni.usd.get_context().get_stage()
            res = stage.GetPrimAtPath(api.camera_path).GetAttribute('ros:resolution')
            robot_camera = bool(res and res.Get())
            window.viewport_widget.set_resolution(tuple(int(v) for v in res.Get()) if robot_camera else (0, 0))
            product = stage.GetPrimAtPath(api.render_product_path)
            if product.IsValid():
                mode = (settings.get('/rtx/rendermode') or 'RealTimePathTracing') if robot_camera else 'RaytracedLighting'
                with Usd.EditContext(stage, stage.GetSessionLayer()):  # the product's own setting beats the carb one
                    product.CreateAttribute('omni:rtx:rendermode', Sdf.ValueTypeNames.Token).Set(mode)

        # runs once now, then on every view change; keep the handle: dropping it unsubscribes
        viewport_sub = window.viewport_api.subscribe_to_view_change(fit_viewport)
        # Until the virtual board has booted (SIM READY) nobody watches: no viewport render, so the 8 s of firmware
        # boot (sim time) is not slowed down by it. The sensors render only for subscribers, none before the bringup.
        booting = not args.shadow
        window.viewport_api.updates_enabled = not booting
    else:
        booting = False
    carton = None
    if args.carton:
        from pxr import Gf, UsdGeom
        xf = UsdGeom.Xformable(omni.usd.get_context().get_stage().GetPrimAtPath('/World/carton'))
        x, y, z, qw, qx, qy, qz = args.carton
        for op in xf.GetOrderedXformOps():
            if op.GetOpName() == 'xformOp:translate':
                op.Set(Gf.Vec3d(x, y, z))
            elif op.GetOpName() == 'xformOp:orient':
                op.Set(Gf.Quatf(qw, qx, qy, qz))
        import rclpy
        import rclpy.signals
        from geometry_msgs.msg import PoseStamped
        if not rclpy.ok():  # Kit owns SIGINT/SIGTERM
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        carton_node = rclpy.create_node('isaac_carton')
        carton = {'pub': carton_node.create_publisher(PoseStamped, '/sim/carton_pose', 1), 'body': None, 'n': 0}
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    t_wall = time.monotonic()
    t_log = (0.0, 0.0)
    while app.is_running():
        app.update()
        if booting and settings.get('/waffle/board_ready'):
            booting = False
            window.viewport_api.updates_enabled = True
            print(f'[run_virtual] board booted in {time.monotonic() - t_wall:.1f} s after Play, viewport on', flush=True)
        # the board clock (waffle.vopencr): unlike the timeline's time it does not go back on Stop -> Play
        sim_t = settings.get('/waffle/sim_time')  # the shadow has no board: the timeline's time
        sim_t, wall_t = float(sim_t if sim_t is not None else timeline.get_current_time()), time.monotonic() - t_wall
        if carton is not None:
            carton['n'] += 1
            if carton['n'] % 20 == 0:  # every 0.2 s of physics, read only
                from isaacsim.core.experimental.prims import RigidPrim
                carton['body'] = carton['body'] or RigidPrim('/World/carton')
                pos, quat = (a.numpy()[0] for a in carton['body'].get_world_poses())
                msg = PoseStamped()
                msg.header.frame_id = 'world'
                msg.header.stamp.sec, msg.header.stamp.nanosec = int(sim_t), int(sim_t % 1 * 1e9)
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, pos)
                msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(float, quat)
                carton['pub'].publish(msg)
        ahead = sim_t - wall_t
        if ahead > 0 and not args.fast:  # at most real time by default: people watch on the wall clock
            time.sleep(ahead)
        if wall_t - t_log[1] >= 10.0:  # below 1.0 the whole robot side (on /clock) runs that much slower
            print(f'[run_virtual] real-time factor {(sim_t - t_log[0]) / (wall_t - t_log[1]):.2f}', flush=True)
            t_log = (sim_t, wall_t)
finally:
    app.close()
