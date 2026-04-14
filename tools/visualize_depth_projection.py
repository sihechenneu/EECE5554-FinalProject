#!/usr/bin/env python3
"""
Depth projection visualizer — debug ghost points in /projected_depth_scan.

Shows a false-colour depth image where each pixel is coloured by what the
ground_projection node does with it:

    GREEN   passes height + range + bin-count filter  → goes into LaserScan
    YELLOW  passes height filter, dropped by range/bin-count
    BLUE    floor  (z_base < min_height)
    RED     ceiling (z_base > max_height)
    GREY    invalid / no depth return

Bird's-Eye View shows the same points top-down with the LaserScan rings.

No RGB required — subscribes only to depth image + camera_info + scan.

Usage:
    python3 tools/visualize_depth_projection.py \\
        --ros-args -p min_height:=0.05 -p max_height:=0.40 \\
                   -p range_min:=0.1  -p range_max:=1.0 \\
                   -p downsample_step:=3 -p min_points_per_bin:=3 \\
                   -p crop_right_ratio:=0.33
"""

import math
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.time
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, LaserScan
import tf2_ros

_BEV_PX    = 500
_BEV_M     = 3.0
_BEV_SCALE = _BEV_PX / _BEV_M
_BEV_CX    = _BEV_PX // 2
_BEV_CY    = _BEV_PX // 2

# BGR colours
_COL_GREEN  = (40,  220, 40)
_COL_YELLOW = (40,  180, 180)
_COL_BLUE   = (180, 40,  40)
_COL_RED    = (40,  40,  180)
_COL_CYAN   = (255, 255, 0)
_COL_GREY   = (60,  60,  60)

_TF_TTL = 5.0


def _bev_base():
    img = np.zeros((_BEV_PX, _BEV_PX, 3), dtype=np.uint8)
    step = int(0.5 * _BEV_SCALE)
    for off in range(0, _BEV_PX // 2 + 1, step):
        for s in (-1, 1):
            cv2.line(img, (_BEV_CX+s*off, 0), (_BEV_CX+s*off, _BEV_PX), (40,40,40), 1)
            cv2.line(img, (0, _BEV_CY+s*off), (_BEV_PX, _BEV_CY+s*off), (40,40,40), 1)
    for r in (0.5, 1.0, 1.5, 2.0):
        cv2.circle(img, (_BEV_CX, _BEV_CY), int(r*_BEV_SCALE), (55,55,55), 1)
    cv2.circle(img, (_BEV_CX, _BEV_CY), 7, (255,255,255), -1)
    cv2.putText(img, 'fwd', (_BEV_CX-12, 14), cv2.FONT_HERSHEY_PLAIN, 0.9, (140,140,140), 1)
    return img


def _scatter(img, px, py, col):
    ok = (px >= 1) & (px < img.shape[1]-1) & (py >= 1) & (py < img.shape[0]-1)
    px, py = px[ok], py[ok]
    img[py,   px  ] = col
    img[py-1, px  ] = col
    img[py+1, px  ] = col
    img[py,   px-1] = col
    img[py,   px+1] = col


class Viz(Node):

    def __init__(self):
        super().__init__('depth_projection_visualizer')
        self.declare_parameter('min_height',         0.05)
        self.declare_parameter('max_height',         0.40)
        self.declare_parameter('range_min',          0.1)
        self.declare_parameter('range_max',          1.0)
        self.declare_parameter('downsample_step',    2)
        self.declare_parameter('min_points_per_bin', 3)
        self.declare_parameter('crop_right_ratio',   0.33)
        self.declare_parameter('ground_margin',      0.05)

        self.bridge     = CvBridge()
        self._info      = None
        self._scan      = None
        self._pending   = None

        self.tf_buf = tf2_ros.Buffer()
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        self._R     = None
        self._R_exp = 0.0

        self._bev0  = _bev_base()
        self._ug = self._vg = self._uv_shape = None

        self.create_subscription(CameraInfo, '/oakd/stereo/camera_info',
                                 lambda m: setattr(self, '_info', m), 10)
        self.create_subscription(LaserScan,  '/projected_depth_scan',
                                 lambda m: setattr(self, '_scan', m), 10)
        self.create_subscription(Image, '/oakd/stereo/image_raw',
                                 self._depth_cb, 5)

        self.get_logger().info(
            'Visualizer ready — waiting for /oakd/stereo/image_raw …  Press Q to quit.')

    # ── TF (cached) ───────────────────────────────────────────────────────────

    def _get_R(self, frame_id):
        now = time.monotonic()
        if self._R is None or now > self._R_exp:
            try:
                tf = self.tf_buf.lookup_transform(
                    'base_link', frame_id, rclpy.time.Time(), Duration(seconds=0.5))
                t = tf.transform.translation
                r = tf.transform.rotation
                qx, qy, qz, qw = r.x, r.y, r.z, r.w
                self._R = np.array([
                    [1-2*qy**2-2*qz**2,   2*qx*qy-2*qz*qw,   2*qx*qz+2*qy*qw, t.x],
                    [  2*qx*qy+2*qz*qw, 1-2*qx**2-2*qz**2,   2*qy*qz-2*qx*qw, t.y],
                    [  2*qx*qz-2*qy*qw,   2*qy*qz+2*qx*qw, 1-2*qx**2-2*qy**2, t.z],
                ], dtype=np.float32)
                self._R_exp = now + _TF_TTL
                self.get_logger().debug(f'TF cam→base cached (frame={frame_id})')
            except Exception as e:
                self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=3.0)
                return None
        return self._R

    # ── Depth callback ────────────────────────────────────────────────────────

    def _depth_cb(self, msg):
        if self._info is None:
            self.get_logger().warn('No camera_info yet', throttle_duration_sec=5.0)
            return

        R = self._get_R(msg.header.frame_id)
        if R is None:
            return

        p = lambda n: self.get_parameter(n).value
        min_h   = p('min_height');       max_h   = p('max_height')
        rng_min = p('range_min');        rng_max = p('range_max')
        step    = p('downsample_step');  min_pts = p('min_points_per_bin')

        try:
            cv_d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(str(e))
            return

        depth_f = np.asarray(cv_d, dtype=np.float32)
        if cv_d.dtype == np.uint16:
            depth_f *= 0.001
        dh, dw = depth_f.shape

        # ── Downsample ────────────────────────────────────────────────────
        ds = depth_f[::step, ::step]
        s  = float(step)
        fx = self._info.k[0]/s;  cx = self._info.k[2]/s
        fy = self._info.k[4]/s;  cy = self._info.k[5]/s
        h_ds, w_ds = ds.shape

        if self._uv_shape != (h_ds, w_ds):
            self._ug, self._vg = np.meshgrid(
                np.arange(w_ds, dtype=np.float32),
                np.arange(h_ds, dtype=np.float32))
            self._uv_shape = (h_ds, w_ds)

        # ── Arm crop mask (match depth_to_scan_node) ─────────────────
        crop_ratio = p('crop_right_ratio')
        crop_cols = int(w_ds * crop_ratio)
        crop_mask = np.ones((h_ds, w_ds), dtype=bool)
        if crop_cols > 0:
            crop_mask[:, (w_ds - crop_cols):] = False

        valid = (ds > 0.1) & (ds < rng_max + 1.0) & crop_mask
        z_c = ds[valid]
        x_c = (self._ug[valid] - cx) * z_c / fx
        y_c = (self._vg[valid] - cy) * z_c / fy

        x_b = R[0,0]*x_c + R[0,1]*y_c + R[0,2]*z_c + R[0,3]
        y_b = R[1,0]*x_c + R[1,1]*y_c + R[1,2]*z_c + R[1,3]
        z_b = R[2,0]*x_c + R[2,1]*y_c + R[2,2]*z_c + R[2,3]

        # ── Classify (with dynamic ground plane) ─────────────────────────
        ground_z = float(np.median(z_b))
        ground_margin = p('ground_margin')
        adaptive_min = max(min_h, ground_z + ground_margin)

        in_h  = (z_b >= adaptive_min) & (z_b <= max_h)
        r_b   = np.hypot(x_b, y_b)
        in_r  = (r_b >= rng_min) & (r_b <= rng_max)

        scan_contrib = np.zeros(len(z_b), bool)
        hr = in_h & in_r
        if hr.any():
            bidx   = np.clip(
                ((np.arctan2(y_b[hr], x_b[hr]) + math.pi) / math.radians(1.0)
                 ).astype(np.int32), 0, 359)
            counts = np.bincount(bidx, minlength=360)
            scan_contrib[np.where(hr)[0][counts[bidx] >= min_pts]] = True

        too_low  = z_b < adaptive_min
        too_high = z_b > max_h
        ht_filt  = in_h & ~scan_contrib

        # ── False-colour depth image ──────────────────────────────────────
        rows = np.where(valid)[0] * step
        cols = np.where(valid)[1] * step
        np.clip(rows, 0, dh-1, out=rows)
        np.clip(cols, 0, dw-1, out=cols)

        # Normalise depth for grey background
        vis = np.zeros((dh, dw, 3), dtype=np.uint8)
        d_norm = np.clip(depth_f / rng_max, 0, 1)
        grey = (d_norm * 80).astype(np.uint8)
        vis[:,:,0] = vis[:,:,1] = vis[:,:,2] = grey

        for mask, col in (
            (too_low,      _COL_BLUE),
            (too_high,     _COL_RED),
            (ht_filt,      _COL_YELLOW),
            (scan_contrib, _COL_GREEN),
        ):
            if mask.any():
                vis[rows[mask], cols[mask]] = col

        # Darken the cropped arm region and draw boundary
        if crop_cols > 0:
            crop_px = (w_ds - crop_cols) * step
            crop_px = min(crop_px, dw)
            vis[:, crop_px:] = vis[:, crop_px:] // 3
            cv2.line(vis, (crop_px, 0), (crop_px, dh-1), (0, 0, 255), 1)

        # ── Stats overlay ─────────────────────────────────────────────────
        n_total  = int(valid.sum())
        n_green  = int(scan_contrib.sum())
        n_yellow = int(ht_filt.sum())
        n_floor  = int(too_low.sum())
        n_ceil   = int(too_high.sum())
        stats = (f'total={n_total} '
                 f'scan(G)={n_green} '
                 f'ht_filt(Y)={n_yellow} '
                 f'floor(B)={n_floor} '
                 f'ceil(R)={n_ceil}')
        cv2.putText(vis, stats, (6, dh-8),
                    cv2.FONT_HERSHEY_PLAIN, 0.85, (220,220,220), 1)
        ground_stats = f'ground_z={ground_z:.3f} adaptive_min={adaptive_min:.3f}'
        cv2.putText(vis, ground_stats, (6, dh-22),
                    cv2.FONT_HERSHEY_PLAIN, 0.85, (220,220,220), 1)

        # Legend
        leg = np.zeros((18, dw, 3), dtype=np.uint8)
        items = [(_COL_GREEN,'scan'),(_COL_YELLOW,'ht_filt'),
                 (_COL_BLUE,'floor'),(_COL_RED,'ceiling'),
                 ((80,80,80),'cropped')]
        xo = 4
        for col, lbl in items:
            cv2.rectangle(leg, (xo,2),(xo+8,14), col, -1)
            cv2.putText(leg, lbl, (xo+10,13), cv2.FONT_HERSHEY_PLAIN, 0.75, (200,200,200), 1)
            xo += 90

        # ── BEV ───────────────────────────────────────────────────────────
        bev = self._bev0.copy()
        px_all = (_BEV_CX - y_b * _BEV_SCALE).astype(np.int32)
        py_all = (_BEV_CY - x_b * _BEV_SCALE).astype(np.int32)
        for mask, col in (
            (too_low,      _COL_BLUE),
            (too_high,     _COL_RED),
            (ht_filt,      _COL_YELLOW),
            (scan_contrib, _COL_GREEN),
        ):
            if mask.any():
                _scatter(bev, px_all[mask], py_all[mask], col)

        scan = self._scan
        if scan is not None:
            arr = np.asarray(scan.ranges, dtype=np.float32)
            ok  = np.isfinite(arr) & (arr >= scan.range_min) & (arr <= scan.range_max)
            if ok.any():
                ang  = scan.angle_min + np.where(ok)[0] * scan.angle_increment
                rng  = arr[ok]
                xb_s = (rng * np.cos(ang)).astype(np.float32)
                yb_s = (rng * np.sin(ang)).astype(np.float32)
                px_s = (_BEV_CX - yb_s * _BEV_SCALE).astype(np.int32)
                py_s = (_BEV_CY - xb_s * _BEV_SCALE).astype(np.int32)
                _scatter(bev, px_s, py_s, _COL_CYAN)

        cv2.putText(bev, stats, (6, _BEV_PX-8),
                    cv2.FONT_HERSHEY_PLAIN, 0.8, (200,200,200), 1)

        self._pending = (np.vstack([vis, leg]), bev)


def main(args=None):
    rclpy.init(args=args)
    node = Viz()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    t = threading.Thread(target=executor.spin, daemon=True)
    t.start()

    cv2.namedWindow('Depth Classification', cv2.WINDOW_NORMAL)
    cv2.namedWindow("Bird's Eye View",      cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Bird's Eye View", _BEV_PX, _BEV_PX)

    try:
        while rclpy.ok():
            p = node._pending
            if p is not None:
                node._pending = None
                cv2.imshow('Depth Classification', p[0])
                cv2.imshow("Bird's Eye View",      p[1])
            if cv2.waitKey(20) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        t.join(timeout=2.0)
        node.destroy_node()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
