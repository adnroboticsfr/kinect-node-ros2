#!/usr/bin/env python3
import ctypes, numpy as np, rclpy, math, threading, time
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan, CameraInfo
from std_msgs.msg import Float32

# ── libfreenect API ───────────────────────────────────────────────────────────
_lib = ctypes.CDLL('libfreenect.so')
_lib.freenect_init.restype               = ctypes.c_int
_lib.freenect_shutdown.restype           = ctypes.c_int
_lib.freenect_open_device.restype        = ctypes.c_int
_lib.freenect_close_device.restype       = ctypes.c_int
_lib.freenect_set_depth_callback.restype = None
_lib.freenect_set_video_callback.restype = None
_lib.freenect_start_depth.restype        = ctypes.c_int
_lib.freenect_stop_depth.restype         = ctypes.c_int
_lib.freenect_start_video.restype        = ctypes.c_int
_lib.freenect_stop_video.restype         = ctypes.c_int
_lib.freenect_process_events.restype     = ctypes.c_int
_lib.freenect_set_tilt_degs.restype      = ctypes.c_int
_lib.freenect_update_tilt_state.restype  = ctypes.c_int
_lib.freenect_set_log_level.restype      = None

FREENECT_RESOLUTION_MEDIUM = 1
FREENECT_DEPTH_11BIT       = 0
FREENECT_VIDEO_RGB         = 0
DEPTH_W, DEPTH_H           = 640, 480
RGB_W,   RGB_H             = 640, 480


class FreenectFrameMode(ctypes.Structure):
    _fields_ = [
        ('reserved',               ctypes.c_uint32),
        ('resolution',             ctypes.c_int),
        ('dummy',                  ctypes.c_int),
        ('bytes',                  ctypes.c_int),
        ('width',                  ctypes.c_uint16),
        ('height',                 ctypes.c_uint16),
        ('data_bits_per_pixel',    ctypes.c_uint8),
        ('padding_bits_per_pixel', ctypes.c_uint8),
        ('framerate',              ctypes.c_uint8),
        ('is_valid',               ctypes.c_uint8),
    ]


_lib.freenect_find_depth_mode.restype  = FreenectFrameMode
_lib.freenect_find_depth_mode.argtypes = [ctypes.c_int, ctypes.c_int]
_lib.freenect_set_depth_mode.argtypes  = [ctypes.c_void_p, FreenectFrameMode]
_lib.freenect_set_depth_mode.restype   = ctypes.c_int
_lib.freenect_find_video_mode.restype  = FreenectFrameMode
_lib.freenect_find_video_mode.argtypes = [ctypes.c_int, ctypes.c_int]
_lib.freenect_set_video_mode.argtypes  = [ctypes.c_void_p, FreenectFrameMode]
_lib.freenect_set_video_mode.restype   = ctypes.c_int

# LaserScan geometry (FOV horizontal Kinect 360)
_FOV       = math.radians(57.8)
_N         = DEPTH_W
_INC       = _FOV / (_N - 1)
_ANGLE_MIN = -_FOV / 2
_ANGLE_MAX  = _ANGLE_MIN + (_N - 1) * _INC
_COS       = np.cos(np.linspace(_ANGLE_MIN, _ANGLE_MAX, _N)).astype(np.float32)

# Lignes depth utilisées pour le scan (médiane sur 16px autour du centre)
_SCAN_ROW_MIN = 232
_SCAN_ROW_MAX = 248


class KinectNode(Node):
    def __init__(self):
        super().__init__('kinect_node')

        self.pub_depth      = self.create_publisher(Image,      '/kinect/depth/image_raw',   5)
        self.pub_depth_info = self.create_publisher(CameraInfo, '/kinect/depth/camera_info', 5)
        self.pub_rgb        = self.create_publisher(Image,      '/kinect/rgb/image_raw',      5)
        self.pub_rgb_info   = self.create_publisher(CameraInfo, '/kinect/rgb/camera_info',   5)
        self.pub_scan       = self.create_publisher(LaserScan,  '/scan',         10)
        self.pub_scan_raw   = self.create_publisher(LaserScan,  '/scan_kinect',  10)
        self.create_subscription(Float32, '/kinect/tilt', self._tilt_cb, 10)

        self._depth_info = self._make_camera_info('kinect_depth')
        self._rgb_info   = self._make_camera_info('kinect_rgb')

        self._depth_buf   = np.zeros((DEPTH_H, DEPTH_W), dtype=np.uint16)
        self._depth_ready = threading.Event()
        self._depth_lock  = threading.Lock()
        self._last_depth_t = 0.0

        self._rgb_buf   = np.zeros((RGB_H, RGB_W, 3), dtype=np.uint8)
        self._rgb_ready = threading.Event()
        self._rgb_lock  = threading.Lock()

        self._tilt_target = None
        self._tilt_lock   = threading.Lock()

        # Open freenect device
        self._ctx = ctypes.POINTER(ctypes.c_void_p)()
        self._dev = ctypes.POINTER(ctypes.c_void_p)()
        _lib.freenect_init.argtypes        = [ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p)), ctypes.c_void_p]
        _lib.freenect_open_device.argtypes = [ctypes.POINTER(ctypes.c_void_p),
                                               ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p)),
                                               ctypes.c_int]
        if _lib.freenect_init(ctypes.byref(self._ctx), None) < 0:
            raise RuntimeError('freenect_init failed')
        _lib.freenect_set_log_level(self._ctx, ctypes.c_int(0))
        if _lib.freenect_open_device(self._ctx, ctypes.byref(self._dev), 0) < 0:
            raise RuntimeError('freenect_open_device failed')

        # Depth
        DEPTH_CB = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32)
        self._depth_cb_ref = DEPTH_CB(self._on_depth)
        _lib.freenect_set_depth_callback(self._dev, self._depth_cb_ref)
        dmode = _lib.freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_11BIT)
        self.get_logger().info(f'depth mode valid={dmode.is_valid} {dmode.width}x{dmode.height}')
        if not dmode.is_valid:
            raise RuntimeError('freenect_find_depth_mode invalid')
        _lib.freenect_set_depth_mode(self._dev, dmode)
        if _lib.freenect_start_depth(self._dev) < 0:
            raise RuntimeError('freenect_start_depth failed')

        # Video RGB — callback + mode préparés, stream démarré à la demande
        VIDEO_CB = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32)
        self._video_cb_ref = VIDEO_CB(self._on_video)
        _lib.freenect_set_video_callback(self._dev, self._video_cb_ref)
        vmode = _lib.freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB)
        self.get_logger().info(f'video mode valid={vmode.is_valid} {vmode.width}x{vmode.height}')
        if not vmode.is_valid:
            raise RuntimeError('freenect_find_video_mode invalid')
        _lib.freenect_set_video_mode(self._dev, vmode)
        # freenect_start_video appelé dynamiquement dans cb() selon les subscribers

        self._video_running = False

        self._running = True
        self._event_thread = threading.Thread(target=self._event_loop, daemon=True)
        self._event_thread.start()

        self.timer = self.create_timer(0.2, self.cb)
        self.get_logger().info('Kinect node ready (depth 16UC1-mm + RGB rgb8)')

    def _make_camera_info(self, frame_id):
        ci = CameraInfo()
        ci.header.frame_id = frame_id
        ci.width  = DEPTH_W
        ci.height = DEPTH_H
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        # Intrinsèques standard Kinect 360 (fx=fy=525, cx=319.5, cy=239.5)
        ci.k = [525.0, 0.0, 319.5, 0.0, 525.0, 239.5, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [525.0, 0.0, 319.5, 0.0, 0.0, 525.0, 239.5, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def _on_depth(self, dev, data_ptr, timestamp):
        # Rate-limit à ~5fps — publie directement depuis le callback
        # (évite la dépendance au timer ROS2 et le problème de GIL starvation)
        t = time.monotonic()
        if t - self._last_depth_t < 0.15:
            return
        self._last_depth_t = t
        raw = (ctypes.c_uint16 * (DEPTH_W * DEPTH_H)).from_address(data_ptr)
        arr = np.frombuffer(raw, dtype=np.uint16).copy().reshape((DEPTH_H, DEPTH_W))

        stamp = self.get_clock().now().to_msg()

        # Depth 16UC1 en mm
        valid    = (arr > 0) & (arr < 2047)
        depth_m  = np.where(valid, 1.0 / (arr * -0.0030711016 + 3.3309495161), 0.0)
        depth_mm = np.where(valid & (depth_m > 0.3) & (depth_m < 8.0),
                            depth_m * 1000, 0).astype(np.uint16)
        dmsg = Image()
        dmsg.header.stamp    = stamp
        dmsg.header.frame_id = 'kinect_depth'
        dmsg.height = DEPTH_H; dmsg.width = DEPTH_W
        dmsg.encoding = '16UC1'; dmsg.step = DEPTH_W * 2
        dmsg.data = depth_mm.tobytes()
        self.pub_depth.publish(dmsg)
        self._depth_info.header.stamp = stamp
        self.pub_depth_info.publish(self._depth_info)

        # LaserScan
        self._pub_scan(arr, stamp)

        # Signal pour le timer (RGB)
        with self._depth_lock:
            self._depth_buf = arr
        self._depth_ready.set()

    def _on_video(self, dev, data_ptr, timestamp):
        raw = (ctypes.c_uint8 * (RGB_W * RGB_H * 3)).from_address(data_ptr)
        arr = np.frombuffer(raw, dtype=np.uint8).copy().reshape((RGB_H, RGB_W, 3))
        with self._rgb_lock:
            self._rgb_buf = arr
        self._rgb_ready.set()

    def _event_loop(self):
        # Libère le GIL pendant freenect_process_events (call C pur)
        # Le depth callback Python re-acquiert le GIL brièvement à chaque frame
        # Le rate limiter réduit les copies numpy à ~5fps
        while self._running:
            with self._tilt_lock:
                target = self._tilt_target
                self._tilt_target = None
            if target is not None:
                _lib.freenect_set_tilt_degs(self._dev, ctypes.c_double(target))
                _lib.freenect_update_tilt_state(self._dev)
            _lib.freenect_process_events(self._ctx)
            # Pause plus longue pour laisser le GIL au thread principal ROS2
            time.sleep(0.02)

    def _tilt_cb(self, msg):
        with self._tilt_lock:
            self._tilt_target = max(-30.0, min(30.0, float(msg.data)))

    def cb(self):
        # Depth + scan publiés depuis _on_depth directement
        # Ce timer gère uniquement le streaming RGB (optionnel)
        stamp = self.get_clock().now().to_msg()

        # RGB — démarré/arrêté selon les subscribers pour préserver la bande USB
        has_rgb_sub = self.pub_rgb.get_subscription_count() > 0
        if has_rgb_sub and not self._video_running:
            _lib.freenect_start_video(self._dev)
            self._video_running = True
            self.get_logger().info('RGB streaming started')
        elif not has_rgb_sub and self._video_running:
            _lib.freenect_stop_video(self._dev)
            self._video_running = False
            self.get_logger().info('RGB streaming stopped')

        if self._video_running and self._rgb_ready.is_set():
            with self._rgb_lock:
                rgb = self._rgb_buf.copy()
            rmsg = Image()
            rmsg.header.stamp    = stamp
            rmsg.header.frame_id = 'kinect_rgb'
            rmsg.height = RGB_H; rmsg.width = RGB_W
            rmsg.encoding = 'rgb8'; rmsg.step = RGB_W * 3
            rmsg.data = rgb.tobytes()
            self.pub_rgb.publish(rmsg)
            self._rgb_info.header.stamp = stamp
            self.pub_rgb_info.publish(self._rgb_info)

    def _pub_scan(self, depth, stamp):
        rows  = depth[_SCAN_ROW_MIN:_SCAN_ROW_MAX, :].astype(np.float32)
        valid = (rows > 0) & (rows < 2047)
        d_m   = np.where(valid, 1.0 / (rows * -0.0030711016 + 3.3309495161), np.inf)
        d_m   = np.where((d_m > 0.45) & (d_m < 3.5), d_m, np.inf)
        raw   = np.median(d_m, axis=0)   # médiane en mètres (plus robuste)
        r     = raw / _COS               # correction angulaire
        r     = np.where((r > 0.45) & (r < 3.5), r, np.inf)
        r     = r[::-1]                  # col 0 (gauche image) → angle_max ROS
        scan = LaserScan()
        scan.header.stamp    = stamp
        scan.header.frame_id = 'kinect_depth'
        scan.angle_min       = _ANGLE_MIN
        scan.angle_max       = _ANGLE_MAX
        scan.angle_increment = _INC
        scan.range_min       = 0.45; scan.range_max = 3.5
        scan.scan_time       = 0.2; scan.time_increment = 0.0
        scan.ranges          = r.astype(np.float32).tolist()
        self.pub_scan.publish(scan)
        self.pub_scan_raw.publish(scan)

    def destroy_node(self):
        self._running = False
        _lib.freenect_stop_depth(self._dev)
        if self._video_running:
            _lib.freenect_stop_video(self._dev)
        _lib.freenect_close_device(self._dev)
        _lib.freenect_shutdown(self._ctx)
        super().destroy_node()


def main():
    rclpy.init()
    node = KinectNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
