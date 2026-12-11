"""Kit extension: the USB sensor drivers of the SBC (coin_d4_driver for the LDS-03, realsense2_camera for the D435).

On Play it finds the prims with a ros:topics attribute (robot asset payloads/sensors.usda) and publishes them every
render update with the Lyrical rclpy of the shell that started Isaac (source /opt/ros/lyrical/setup.bash first). It also
publishes /clock, the physics time (the virtual OpenCR's board clock, setting /waffle/sim_time; never reset by
Stop -> Play), once per update just before the sensor messages, and stamps them with it:
the SBC side runs with use_sim_time (robot.launch.py mode:=virtual), as does the virtual OpenCR's firmware, so the
robot keeps the real robot's timing however fast Isaac runs (GUI, cameras on).

Prim attributes:
  string[] ros:topics     one per output; camera_info goes next to each image topic
  token[]  ros:encodings  cameras only: rgb8 (rgb), mono8 (IR), 16UC1 (depth mm), 32FC1 (depth m), one per topic
  int2     ros:resolution cameras only
  float    ros:rate       cameras only, Hz: set as the prim's omni:sensor:tickRate, so it renders at that rate and not on
                          every app update (the LiDAR has its own omni:sensor:tickRate). 15 Hz: 0.64 -> 1.15 x real
                          time (headless --fast, wrist camera on, 2026-12-10). run_virtual.py's motion blur is matched
                          at 15 Hz: another rate needs its exposureFraction matched again
  float    ros:latency_s  cameras only, optional: each frame is published this long after its stamp, the time it was
                          rendered (USB delivery)
  string[] ros:frame_ids  cameras only, optional: frame_id per topic (default: the parent Xform name)
  float    ros:baseline_m cameras only, optional: right stereo camera, camera_info P Tx = -fx * baseline
  float    noise:depth_k_per_m  optional depth noise, sigma(z) = k * z^2
  int      ros:jpeg_quality cameras only, optional (default 80): JPEG quality of <topic>/compressed for colour and IR
  float2   optics:defocus, ros:tone, noise:rgb  colour only, optional: depth-of-field blur, tone, sensor noise (look.py);
           the blur needs a depth output on the same prim (it reads that render's depth)
Next to each image topic, as image_transport adds them on the robot: <topic>/compressed (colour, IR: JPEG; 16UC1 depth:
PNG) and, for 16UC1 depth, <topic>/compressedDepth (PNG after the 12-byte compressed_depth_image_transport header).
They are encoded only while subscribed.
LiDAR range noise is the prim's own omni:sensor:Core:rangeAccuracyM (applied by RTX).
frame_id is the parent Xform name (the URDF frame) unless ros:frame_ids says otherwise.
The setting /exts/waffle.sensors/namespace (e.g. /twin, sim/run_virtual.py --shadow) prefixes every topic, /clock too,
so a shadow in the real robot's ROS domain publishes beside the real drivers.
"""
import math
import struct
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import carb
import numpy as np
import omni.ext
import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd
from pxr import Sdf, Usd, UsdGeom

from .look import look as camera_look, meter as look_meter, params_of as look_params


# The camera prims clip at 1 mm so the colour image shows what touches the gripper (the real colour imager has no near
# limit); the depth keeps the D435's ~0.1 m min-Z by reporting nearer pixels as no return.
DEPTH_MIN_M = np.float32(0.1)

def ns(topic):
    return (carb.settings.get_settings().get('/exts/waffle.sensors/namespace') or '').rstrip('/') + topic

DEPTH = {'16UC1', '32FC1'}
# Auto exposure response: in the real teleop bags (2026-12-01 .. 12-03) the 7 frame means that jumped >10 luma in one
# frame came back with a 1/e time of 0.20 s (p25-p75 0.20-0.40 s, 15 Hz frames). Range: the brightness factor stays
# within these (exposure/gain limits of a camera)
AE_TAU_S, AE_K_RANGE = 0.2, (0.25, 8.0)


class Camera:
    """Renders only while someone subscribes (a render product costs ~10 fps): the publishers always exist, the render
    product is made on the first subscriber and dropped 2 s after the last one leaves."""

    def __init__(self, prim, node, Image, CameraInfo, CompressedImage, image_qos):
        self.node, self.Image, self.CameraInfo, self.frame = node, Image, CameraInfo, prim.GetParent().GetName()
        self.CompressedImage = CompressedImage
        self.jpeg = int(prim.GetAttribute('ros:jpeg_quality').Get()) if prim.HasAttribute('ros:jpeg_quality') else 80
        # colour gain R, G, B on the 8-bit render: the real camera's auto exposure and white balance (none if not authored)
        self.gain = (np.array(prim.GetAttribute('ros:rgb_gain').Get(), np.float32)
                     if prim.HasAttribute('ros:rgb_gain') else None)
        # auto exposure: with ros:ae_target the gain's R:G:B is only the white balance and one brightness factor
        # follows the frame's mean luma to the target, as the real D435 holds its frames at a mean of ~118 whatever the
        # scene (carpet, white board, driving); a fixed gain would clip whites the real keeps
        self.ae_target = float(prim.GetAttribute('ros:ae_target').Get()) if prim.HasAttribute('ros:ae_target') else 0.0
        self.ae_k = None
        self.look = look_params(prim)  # depth-of-field, tone, sensor noise after the render (look.py)
        self.path = str(prim.GetPath())
        w, h = prim.GetAttribute('ros:resolution').Get()
        self.size, self.period = (int(w), int(h)), 1.0 / prim.GetAttribute('ros:rate').Get()
        stage = prim.GetStage()
        with Usd.EditContext(stage, stage.GetSessionLayer()):  # native multi-tick rendering; not saved with the scene
            prim.AddAppliedSchema('OmniSensorAPI')
            prim.CreateAttribute('omni:sensor:tickRate', Sdf.ValueTypeNames.Float).Set(1.0 / self.period)
        self.last_sub = 0.0
        self.latency = float(prim.GetAttribute('ros:latency_s').Get() or 0.0) if prim.HasAttribute('ros:latency_s') else 0.0
        self.held = deque()  # (publish time, job that makes the messages)
        cam = UsdGeom.Camera(prim)
        f = cam.GetFocalLengthAttr().Get()
        aw, ah = cam.GetHorizontalApertureAttr().Get(), cam.GetVerticalApertureAttr().Get()
        fx, fy = f * w / aw, f * h / ah
        # principal point: the image center moved by the aperture offset (in aperture units). A positive horizontal
        # offset moves the film right, so the axis lands left of centre; vertical (USD +Y up, image rows down): same sign.
        # Checked against the render with a board (sim/checks/camera_board.py, 2026-12-03)
        cx = w / 2 - (cam.GetHorizontalApertureOffsetAttr().Get() or 0.0) * w / aw
        cy = h / 2 + (cam.GetVerticalApertureOffsetAttr().Get() or 0.0) * h / ah
        self.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        tx = -fx * (prim.GetAttribute('ros:baseline_m').Get() or 0.0) if prim.HasAttribute('ros:baseline_m') else 0.0
        self.p = [fx, 0.0, cx, tx, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]  # right stereo camera: Tx = -fx * B
        # depth noise sigma(z) = k * z^2 (stereo matching error), none if not authored
        self.depth_k = float(prim.GetAttribute('noise:depth_k_per_m').Get() or 0.0) if prim.HasAttribute('noise:depth_k_per_m') else 0.0
        self.rng = np.random.default_rng()
        self.product, self.annotators, self.outputs = None, {}, []
        self.dispatch, self.last_ref = None, None  # render time of the frame the annotators hold, and of the last one read
        self.worker, self.job = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera'), None
        topics, encodings = prim.GetAttribute('ros:topics').Get(), prim.GetAttribute('ros:encodings').Get()
        frames = prim.GetAttribute('ros:frame_ids').Get() if prim.HasAttribute('ros:frame_ids') else None
        for topic, encoding, frame in zip(topics, encodings, frames or [self.frame] * len(topics)):
            kind = 'distance_to_image_plane' if encoding in DEPTH else 'rgb'
            info = topic.rsplit('/', 1)[0] + '/camera_info'
            packed = {'rgb8': ['compressed'], 'mono8': ['compressed'], '16UC1': ['compressed', 'compressedDepth']}
            packed = [(mode, node.create_publisher(CompressedImage, ns(f'{topic}/{mode}'), image_qos))
                      for mode in packed.get(encoding, [])]
            self.outputs.append((kind, encoding, frame, node.create_publisher(Image, ns(topic), image_qos),
                                 node.create_publisher(CameraInfo, ns(info), 10), packed))

    def render(self, on):
        import omni.replicator.core as rep
        if on and self.product is None:
            self.product = rep.create.render_product(self.path, self.size)
            self.dispatch = rep.AnnotatorRegistry.get_annotator('PostProcessDispatcher')
            self.dispatch.attach(self.product)
            for kind in {o[0] for o in self.outputs}:
                self.annotators[kind] = rep.AnnotatorRegistry.get_annotator(kind)
                self.annotators[kind].attach(self.product)
        elif not on and self.product is not None:
            for a in [self.dispatch, *self.annotators.values()]:
                a.detach()
            self.product.destroy()
            self.product, self.annotators, self.dispatch, self.last_ref = None, {}, None, None

    def publish(self, now, stamp, t):
        # due and made (the physics time sums 10 ms steps: 0.05 may be 0.0499...); a slow one goes out when it is ready
        while self.held and self.held[0][0] <= now + 1e-6 and self.held[0][1].done():
            for pub, msg in self.held.popleft()[1].result():
                pub.publish(msg)
        if any(i.get_subscription_count() or p.get_subscription_count()
               or any(c.get_subscription_count() for _, c in packed) for _, _, _, i, p, packed in self.outputs):
            self.last_sub = now
        self.render(now - self.last_sub < 2.0)
        if self.product is None:
            return
        # The render comes 1-3 updates late: read a frame when its render time moves on and stamp it with that time.
        # That time is on the timeline, which Stop -> Play resets; `now` is not reset, so go through the frame's age.
        d = self.dispatch.get_data() or {}
        if not d.get('referenceTimeDenominator'):
            return
        ref = d['referenceTimeNumerator'] / d['referenceTimeDenominator']
        if ref == self.last_ref:
            return
        self.last_ref = ref
        taken = now - (t - ref)
        if not 0.0 <= taken <= now + 1e-6:
            return  # a frame from before Stop -> Play
        if self.job is not None and not self.job.done():
            return  # the worker is still on the last frame: drop this one, as a USB driver would
        frames = {k: a.get_data() for k, a in self.annotators.items()}
        frames = {k: np.array(d) for k, d in frames.items() if d is not None and d.size}  # own copy for the worker
        ns_taken = int(round(taken * 1e9))
        taken_stamp = type(stamp)(sec=ns_taken // 10**9, nanosec=ns_taken % 10**9)
        # made right away, while the latency runs: the delivery time does not depend on how long that takes
        self.job = self.worker.submit(self.convert, frames, taken_stamp)
        self.held.append((taken + self.latency, self.job))

    def expose(self, pixels):
        """Auto exposure on one rgb8 frame: white balance, then a brightness factor that moves toward
        target / mean luma with time constant AE_TAU_S (frames come one at a time from the single worker)."""
        wb = self.gain / self.gain[1] if self.gain is not None else np.ones(3, np.float32)
        base = pixels.astype(np.float32) * wb
        mean = look_meter(base)  # neutral pixels only (look.py meter)
        want = self.ae_target / max(mean, 1.0)
        a = 1.0 - math.exp(-self.period / AE_TAU_S)
        self.ae_k = want if self.ae_k is None else self.ae_k + a * (want - self.ae_k)
        self.ae_k = min(max(self.ae_k, AE_K_RANGE[0]), AE_K_RANGE[1])
        return np.clip(base * self.ae_k, 0, 255).astype(np.uint8)

    def convert(self, frames, stamp):
        """Worker thread (numpy and OpenCV release the GIL, so this overlaps the next render): [(publisher, message)]"""
        out = []
        for kind, encoding, frame, image_pub, info_pub, packed in self.outputs:
            data = frames.get(kind)
            if data is None:
                continue
            if encoding == 'rgb8':
                pixels = np.ascontiguousarray(data[:, :, :3], dtype=np.uint8)
                exposed = self.expose if self.ae_target else (
                    (lambda x: np.clip(x * self.gain, 0, 255).astype(np.uint8)) if self.gain is not None else None)
                if self.look:  # optics before the exposure, tone and noise after it, as in the camera
                    pixels = camera_look(pixels, frames.get('distance_to_image_plane'), self.look, self.rng, exposed)
                elif exposed is not None:
                    pixels = exposed(pixels)
            elif encoding == 'mono8':  # IR imager: luminance of the render (emitter off, as in d435_stereo.yaml)
                r, g, b = (data[:, :, i].astype(np.uint16) for i in range(3))
                pixels = ((r * 77 + g * 150 + b * 29) >> 8).astype(np.uint8)  # 0.299, 0.587, 0.114 in 1/256
            else:  # no return (sky, beyond the clipping range, nearer than the D435 min-Z) is 0, as the RealSense driver reports it
                metres = np.where(np.isfinite(data) & (data >= DEPTH_MIN_M), data, np.float32(0)).astype(np.float32, copy=False)
                if self.depth_k:  # float32 throughout: this runs on every depth frame
                    metres += (self.rng.standard_normal(metres.shape, dtype=np.float32)
                               * np.float32(self.depth_k) * metres * metres)
                pixels = (np.clip(metres * 1000, 0, 65535).astype('<u2') if encoding == '16UC1'
                          else np.maximum(metres, 0).astype('<f4'))
            h, w = pixels.shape[:2]
            msg = self.Image(height=h, width=w, encoding=encoding, step=pixels.strides[0], data=pixels.tobytes())
            msg.header.stamp, msg.header.frame_id = stamp, frame
            out.append((image_pub, msg))
            out.append((info_pub, self.CameraInfo(header=msg.header, width=w, height=h, distortion_model='plumb_bob',
                                             d=[0.0] * 5, k=self.k, r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], p=self.p)))
            for mode, pub in packed:
                if pub.get_subscription_count():
                    out.append((pub, self.pack(mode, encoding, pixels, msg.header)))
        return out

    def pack(self, mode, encoding, pixels, header):
        """CompressedImage as compressed_image_transport / compressed_depth_image_transport write it."""
        import cv2
        if encoding == '16UC1':
            png = cv2.imencode('.png', pixels)[1].tobytes()
            if mode == 'compressedDepth':  # ConfigHeader {int32 format (INV_DEPTH = 0); float depthParam[2]} + PNG
                return self.CompressedImage(header=header, format='16UC1; compressedDepth png',
                                            data=struct.pack('<iff', 0, 0.0, 0.0) + png)
            return self.CompressedImage(header=header, format='16UC1; png compressed mono16', data=png)
        img = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if encoding == 'rgb8' else pixels
        data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg])[1].tobytes()
        target = 'bgr8' if encoding == 'rgb8' else 'mono8'
        return self.CompressedImage(header=header, format=f'{encoding}; jpeg compressed {target}', data=data)

    def close(self):
        self.worker.shutdown(wait=True)
        self.render(False)
        for _, _, _, image_pub, info_pub, packed in self.outputs:
            for pub in [image_pub, info_pub] + [c for _, c in packed]:
                self.node.destroy_publisher(pub)


class Lidar:
    """RTX LiDAR -> LaserScan as coin_d4_driver publishes it: angle 0..2pi CCW, one bin per firing, 0 = no return.
    Renders only while someone subscribes, like the cameras: the RTX LiDAR alone takes ~30 % of a headless run
    (uncapped 0.80 x real time with it, 1.13 without; 2026-11-30)."""

    def __init__(self, prim, node, LaserScan, qos):
        from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data
        self.node, self.parse, self.LaserScan = node, parse_generic_model_output_data, LaserScan
        self.frame, self.path = prim.GetParent().GetName(), str(prim.GetPath())
        self.sensor, self.last_sub = None, -1e9
        rate = prim.GetAttribute('omni:sensor:Core:scanRateBaseHz').Get()
        self.bins = int(prim.GetAttribute('omni:sensor:Core:patternFiringRateHz').Get() // rate)
        self.scan_time = 1.0 / rate
        self.range = (prim.GetAttribute('omni:sensor:Core:nearRangeM').Get(),
                      prim.GetAttribute('omni:sensor:Core:farRangeM').Get())
        self.pubs = [node.create_publisher(LaserScan, ns(t), qos) for t in prim.GetAttribute('ros:topics').Get()]
        self.last, self.last_pub = None, 0.0

    def render(self, on):
        from isaacsim.sensors.experimental.rtx import LidarSensor
        if on and self.sensor is None:
            self.sensor = LidarSensor(self.path, annotators=['generic-model-output'])
        elif not on and self.sensor is not None:
            self.sensor._invalidate_sensor()  # ponytail: Isaac 6.2 has no public release; drops the render product
            self.sensor = None

    def publish(self, now, stamp, t):
        if any(p.get_subscription_count() for p in self.pubs):
            self.last_sub = now
        self.render(now - self.last_sub < 2.0)
        if self.sensor is None:
            return
        data, _ = self.sensor.get_data('generic-model-output')
        g = self.parse(data) if data is not None else None
        fresh = g is not None and g.numElements > 0 and g.timestampNs != self.last
        if not fresh and now - self.last_pub < self.scan_time:
            return  # nothing hit (open space) still gives an all-zero scan every revolution, like the real driver
        self.last_pub = now
        inc = 2 * math.pi / self.bins
        ranges = np.full(self.bins, np.inf, dtype=np.float32)
        if fresh:
            self.last = g.timestampNs
            az, r = np.radians(np.asarray(g.x, dtype=float)) % (2 * math.pi), np.asarray(g.z, dtype=np.float32)
            np.minimum.at(ranges, np.round(az / inc).astype(int) % self.bins, r)
        ranges[~np.isfinite(ranges)] = 0.0
        msg = self.LaserScan(angle_min=0.0, angle_max=2 * math.pi, angle_increment=inc, scan_time=self.scan_time,
                             time_increment=self.scan_time / (self.bins - 1), range_min=float(self.range[0]),
                             range_max=float(self.range[1]), ranges=ranges.tolist())
        msg.header.stamp, msg.header.frame_id = stamp, self.frame
        for p in self.pubs:
            p.publish(msg)

    def close(self):
        self.render(False)
        for p in self.pubs:
            self.node.destroy_publisher(p)


class SensorDriversExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.node, self.drivers, self.searched, self.run, self.last_time = None, [], None, 0, -1.0
        self.sim_time, self.physics_sub = 0.0, None  # own count, for a stage without the virtual OpenCR
        self.settings = carb.settings.get_settings()
        try:
            import rclpy
            import rclpy.signals
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
            from rosgraph_msgs.msg import Clock
            from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
        except ImportError as e:
            carb.log_error(f'[waffle.sensors] no rclpy ({e}): start Isaac from a shell that sourced /opt/ros/lyrical/setup.bash')
            return
        if not rclpy.ok():  # Kit owns SIGINT/SIGTERM: rclpy must not shut its context down under the app
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.rclpy, self.node = rclpy, rclpy.create_node('isaac_sensor_drivers')
        # images: best effort, keep last 1, like the robot's cameras (robot.launch.py); camera_info stays reliable
        image_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.msgs = dict(Image=Image, CameraInfo=CameraInfo, CompressedImage=CompressedImage, LaserScan=LaserScan,
                         qos=qos_profile_sensor_data,
                         image_qos=image_qos)
        self.clock, self.clock_pub = Clock(), self.node.create_publisher(Clock, ns('/clock'), 10)
        self.physics_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self.on_step)
        self.timeline = omni.timeline.get_timeline_interface()
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.on_update)

    def stamp(self, t):
        self.clock.clock.sec, self.clock.clock.nanosec = int(t), int(round((t % 1) * 1e9)) % 1000000000
        return self.clock.clock

    def on_step(self, dt):
        self.sim_time += dt

    def now(self):
        """Physics time after the last step: the virtual OpenCR's clock, so the board and /clock are one count."""
        t = self.settings.get('/waffle/sim_time')
        return float(t) if t is not None else self.sim_time

    def on_update(self, _):
        try:
            if not self.timeline.is_playing() or not self.rclpy.ok():
                return
            t = self.timeline.get_current_time()
            if t < self.last_time:  # Stop -> Play: a new run
                self.run += 1
            self.last_time = t
            key = (omni.usd.get_context().get_stage_id(), self.run)
            if key != self.searched:
                self.attach(key)
            now = self.now()  # the rendered state is the one after the last physics step
            stamp = type(self.clock.clock)(sec=int(now), nanosec=int(round((now % 1) * 1e9)) % 1000000000)
            self.stamp(now)  # /clock first: no stamp is ever ahead of it
            self.clock_pub.publish(self.clock)
            for d in self.drivers:
                d.publish(now, stamp, t)
            for d in self.drivers:  # surface worker-thread errors here, where they are logged and detach
                job = getattr(d, 'job', None)
                if job is not None and job.done() and job.exception() is not None:
                    raise job.exception()
        except Exception as e:  # never break the app loop
            carb.log_error(f'[waffle.sensors] {e}')
            self.detach()

    def attach(self, key):
        self.detach()
        self.searched = key
        stage = omni.usd.get_context().get_stage()
        m = self.msgs
        for prim in Usd.PrimRange(stage.GetPseudoRoot()) if stage else []:
            if not prim.HasAttribute('ros:topics'):
                continue
            if prim.GetTypeName() == 'OmniLidar':
                self.drivers.append(Lidar(prim, self.node, m['LaserScan'], m['qos']))
            elif prim.IsA(UsdGeom.Camera):
                self.drivers.append(Camera(prim, self.node, m['Image'], m['CameraInfo'], m['CompressedImage'],
                                           m['image_qos']))
            else:
                continue
            print(f'[waffle.sensors] {prim.GetPath()} -> {[ns(t) for t in prim.GetAttribute("ros:topics").Get()]}', flush=True)

    def detach(self):
        for d in self.drivers:
            d.close()
        self.drivers = []

    def on_shutdown(self):
        self.sub = self.physics_sub = None
        if self.node is not None:
            self.detach()
            self.node.destroy_node()
            self.node = None
