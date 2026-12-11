"""ctypes binding of bin/libvopencr.so: the unmodified OpenCR firmware on the host HAL (see native/).

One board per process: the firmware keeps static state, so a fresh power-on needs a new process (like a power cycle).
"""
import atexit
import ctypes
from pathlib import Path

LIB = Path(__file__).resolve().parents[2] / 'bin' / 'libvopencr.so'
D2, D3, D5, I7 = ctypes.c_double * 2, ctypes.c_double * 3, ctypes.c_double * 5, ctypes.c_int * 7


class Board:
    def __init__(self, port='/tmp/vopencr', start_joints=(0.0, -1.57, 1.37, 0.26, 0.0), kinematic=False):
        """Power on. start_joints: joint1-4 and the gripper servo angle at power-on [rad].
        kinematic=True: no simulator, the servos reach their setpoints by themselves (tests, ROS-only runs)."""
        if not LIB.exists():
            raise FileNotFoundError(f'{LIB} missing: run native/build.sh')
        self.lib = ctypes.CDLL(str(LIB))
        self.lib.vo_start.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        rc = self.lib.vo_start(port.encode(), D5(*start_joints), int(kinematic))
        if rc != 0:
            raise RuntimeError(f'vo_start failed ({rc})')
        self.port = port
        atexit.register(self.stop)  # power off before the interpreter tears the firmware thread down

    def targets(self):
        """Servo setpoints: wheel L/R velocity [rad/s], joint1-4 + gripper servo angle [rad], torque on (7 servos)."""
        w, j, t = D2(), D5(), I7()
        self.lib.vo_get_targets(w, j, t)
        return list(w), list(j), list(t)

    def set_state(self, wheel_pos, wheel_vel, joint_pos, joint_vel, gyro, acc, current=None):
        """Measured state: wheel / servo angles and velocities, joint currents [A] (optional), IMU in imu_link."""
        self.lib.vo_set_state(D2(*wheel_pos), D2(*wheel_vel), D5(*joint_pos), D5(*joint_vel),
                              D5(*current) if current is not None else None, D3(*gyro), D3(*acc))

    def set_time(self, t):
        """Physics time [s]: the board's clock from now on (sim time; monotonic across runs)."""
        self.lib.vo_set_time(ctypes.c_double(t))

    def ready(self):
        """The firmware has booted (setup() returned): the board answers on the port, the bringup can start."""
        if not hasattr(self.lib, 'vo_ready'):  # a libvopencr.so built before 2026-12-09: say booted, never hold the viewport
            return True
        return bool(self.lib.vo_ready())

    def resync(self):
        """The plant was reset under the board (Stop -> Play): call after set_state, servos hold the new pose."""
        self.lib.vo_resync()

    def stop(self):
        self.lib.vo_stop()


if __name__ == '__main__':  # board without a simulator: python3 -m waffle.vopencr.native [--port /tmp/vopencr]
    import argparse
    import signal
    import sys
    ap = argparse.ArgumentParser(description='virtual OpenCR, kinematic servos (no simulator)')
    ap.add_argument('--port', default='/tmp/vopencr')
    args = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    Board(args.port, kinematic=True)
    try:
        signal.pause()
    except KeyboardInterrupt:
        pass
