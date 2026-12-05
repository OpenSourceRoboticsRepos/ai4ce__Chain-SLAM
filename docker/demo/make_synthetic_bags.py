#!/usr/bin/env python3
"""Generate synthetic multi-session ROS1 bags for the Chain-SLAM demo.

World: flat ground + randomly placed box "buildings" and poles around a
circular road (radius R). A vehicle carrying a 32-beam Velodyne-like LiDAR,
an IMU (200 Hz, co-located, identity extrinsic) and a GNSS receiver (10 Hz)
drives counter-clockwise around the road. Each session starts at a different
point of the circle (different heading), so every session has its own
odometry frame and must be aligned to the loaded map by Chain-SLAM's
GPS-triggered FPFH/RANSAC map merge, followed by direct + chained loop
closures.

Topics (match docker/demo/synthetic_demo.yaml):
  /lidar/points  sensor_msgs/PointCloud2  (x,y,z,intensity,time[us],ring)
  /imu/data      sensor_msgs/Imu
  /gps/fix       sensor_msgs/NavSatFix

Also writes <out>/gt_session<k>.txt : "t x y z yaw" ground truth in the world
frame at 100 Hz.
"""
import argparse, math, os, sys
import numpy as np
import rosbag, rospy
from sensor_msgs.msg import PointCloud2, PointField, Imu, NavSatFix, NavSatStatus

G = 9.81
R_ROAD = 25.0
V_MAX = 5.0
H_SENSOR = 1.8
LAT0, LON0, ALT0 = 40.6943, -73.9865, 10.0   # arbitrary reference point
N_RINGS = 32
ELEV = np.deg2rad(np.linspace(-30.67, 10.67, N_RINGS))
N_AZ = 720
SCAN_DT = 0.1


def make_world(seed=7):
    rng = np.random.default_rng(seed)
    boxes = []
    # buildings outside the road
    for _ in range(45):
        r = rng.uniform(R_ROAD + 7, R_ROAD + 40)
        a = rng.uniform(0, 2 * np.pi)
        cx, cy = r * np.cos(a), r * np.sin(a)
        sx, sy = rng.uniform(2, 9, size=2)
        h = rng.uniform(3, 16)
        boxes.append([cx - sx / 2, cy - sy / 2, 0, cx + sx / 2, cy + sy / 2, h])
    # buildings inside the loop
    for _ in range(12):
        r = rng.uniform(0, R_ROAD - 9)
        a = rng.uniform(0, 2 * np.pi)
        cx, cy = r * np.cos(a), r * np.sin(a)
        sx, sy = rng.uniform(2, 7, size=2)
        h = rng.uniform(2, 12)
        boxes.append([cx - sx / 2, cy - sy / 2, 0, cx + sx / 2, cy + sy / 2, h])
    # poles / trees along the road edges
    for _ in range(40):
        side = rng.choice([-1, 1])
        r = R_ROAD + side * rng.uniform(4.0, 5.5)
        a = rng.uniform(0, 2 * np.pi)
        cx, cy = r * np.cos(a), r * np.sin(a)
        s = rng.uniform(0.2, 0.6)
        h = rng.uniform(3, 7)
        boxes.append([cx - s, cy - s, 0, cx + s, cy + s, h])
    return np.array(boxes, dtype=np.float64)


def raycast(o, d, boxes, max_range=100.0):
    """o: (N,3) origins, d: (N,3) unit dirs. Returns range (N,) (inf = no hit)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / d
        lo = boxes[None, :, 0:3]
        hi = boxes[None, :, 3:6]
        t1 = (lo - o[:, None, :]) * inv[:, None, :]
        t2 = (hi - o[:, None, :]) * inv[:, None, :]
        tmin = np.nanmax(np.minimum(t1, t2), axis=2)
        tmax = np.nanmin(np.maximum(t1, t2), axis=2)
        hit = (tmax >= tmin) & (tmax > 0.5)
        tb = np.where(hit, np.maximum(tmin, 0.5), np.inf).min(axis=1)
        tg = np.where(d[:, 2] < -1e-6, -o[:, 2] / d[:, 2], np.inf)
    t = np.minimum(tb, tg)
    t[t > max_range] = np.inf
    return t


class Trajectory:
    """CCW drive on the circle, starting at angle theta0, with smooth speed ramps."""

    def __init__(self, theta0, t_static=3.0, t_ramp=4.0, t_cruise=40.0, t_end=2.0):
        self.theta0 = theta0
        self.T = [t_static, t_static + t_ramp, t_static + t_ramp + t_cruise,
                  t_static + 2 * t_ramp + t_cruise]
        self.duration = self.T[3] + t_end
        self.dt = 1e-3
        ts = np.arange(0, self.duration + 1.0, self.dt)
        v = np.array([self._v(t) for t in ts])
        s = np.concatenate([[0], np.cumsum(0.5 * (v[1:] + v[:-1]) * self.dt)])
        self.ts, self.vs, self.ss = ts, v, s

    def _v(self, t):
        T = self.T
        if t < T[0]:
            return 0.0
        if t < T[1]:
            return V_MAX * 0.5 * (1 - math.cos(math.pi * (t - T[0]) / (T[1] - T[0])))
        if t < T[2]:
            return V_MAX
        if t < T[3]:
            return V_MAX * 0.5 * (1 + math.cos(math.pi * (t - T[2]) / (T[3] - T[2])))
        return 0.0

    def _a(self, t):
        T = self.T
        if T[0] <= t < T[1]:
            w = math.pi / (T[1] - T[0])
            return V_MAX * 0.5 * w * math.sin(w * (t - T[0]))
        if T[2] <= t < T[3]:
            w = math.pi / (T[3] - T[2])
            return -V_MAX * 0.5 * w * math.sin(w * (t - T[2]))
        return 0.0

    def state(self, t):
        t = np.atleast_1d(t)
        s = np.interp(t, self.ts, self.ss)
        v = np.interp(t, self.ts, self.vs)
        th = self.theta0 + s / R_ROAD
        pos = np.stack([R_ROAD * np.cos(th), R_ROAD * np.sin(th), np.full_like(th, H_SENSOR)], axis=1)
        yaw = th + np.pi / 2
        return pos, yaw, v


def enu_to_llh(x, y, z):
    lat = LAT0 + np.rad2deg(y / 6378137.0)
    lon = LON0 + np.rad2deg(x / (6378137.0 * math.cos(math.radians(LAT0))))
    return lat, lon, ALT0 + z


def write_session(path, gt_path, traj, t0, boxes, rng):
    az = np.linspace(0, 2 * np.pi, N_AZ, endpoint=False)
    ce, se = np.cos(ELEV), np.sin(ELEV)
    fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
              PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1),
              PointField('time', 16, PointField.FLOAT32, 1), PointField('ring', 20, PointField.UINT16, 1)]
    dtype = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'time', 'ring'],
                      'formats': ['<f4', '<f4', '<f4', '<f4', '<f4', '<u2'],
                      'offsets': [0, 4, 8, 12, 16, 20], 'itemsize': 24})
    n_scans = 0
    with rosbag.Bag(path, 'w') as bag:
        # IMU 200 Hz
        for t in np.arange(0, traj.duration, 0.005):
            _, yaw, v = traj.state(t)
            yaw, v = yaw[0], v[0]
            a_t = traj._a(t)
            m = Imu()
            m.header.stamp = rospy.Time.from_sec(t0 + t)
            m.header.frame_id = 'imu'
            m.orientation.w = 1.0
            m.angular_velocity.z = v / R_ROAD + rng.normal(0, 0.002)
            m.angular_velocity.x = rng.normal(0, 0.002)
            m.angular_velocity.y = rng.normal(0, 0.002)
            m.linear_acceleration.x = a_t + rng.normal(0, 0.02)
            m.linear_acceleration.y = v * v / R_ROAD + rng.normal(0, 0.02)
            m.linear_acceleration.z = G + rng.normal(0, 0.02)
            bag.write('/imu/data', m, m.header.stamp)
        # GNSS 10 Hz
        for t in np.arange(0.05, traj.duration, 0.1):
            pos, _, _ = traj.state(t)
            lat, lon, alt = enu_to_llh(pos[0, 0] + rng.normal(0, 0.05), pos[0, 1] + rng.normal(0, 0.05), pos[0, 2])
            m = NavSatFix()
            m.header.stamp = rospy.Time.from_sec(t0 + t)
            m.header.frame_id = 'gps'
            m.status.status = NavSatStatus.STATUS_FIX
            m.status.service = NavSatStatus.SERVICE_GPS
            m.latitude, m.longitude, m.altitude = lat, lon, alt
            m.position_covariance = [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.04]
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            bag.write('/gps/fix', m, m.header.stamp)
        # LiDAR 10 Hz, motion-distorted (each azimuth column at its own time)
        for ts in np.arange(0.1, traj.duration - SCAN_DT, SCAN_DT):
            toff = az / (2 * np.pi) * SCAN_DT                      # (N_AZ,)
            pos, yaw, _ = traj.state(ts + toff)                   # per column pose
            # body-frame ray directions (N_AZ, N_RINGS, 3)
            db = np.stack([np.cos(az)[:, None] * ce[None, :],
                           np.sin(az)[:, None] * ce[None, :],
                           np.broadcast_to(se[None, :], (N_AZ, N_RINGS))], axis=2)
            cy, sy = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
            dw = np.stack([cy * db[..., 0] - sy * db[..., 1], sy * db[..., 0] + cy * db[..., 1], db[..., 2]], axis=2)
            o = np.broadcast_to(pos[:, None, :], dw.shape)
            r = raycast(o.reshape(-1, 3), dw.reshape(-1, 3), boxes).reshape(N_AZ, N_RINGS)
            ok = np.isfinite(r)
            r = np.where(ok, r + rng.normal(0, 0.01, size=r.shape), 0.0)
            pts = db * r[..., None]
            out = np.zeros(int(ok.sum()), dtype=dtype)
            out['x'] = pts[..., 0][ok]
            out['y'] = pts[..., 1][ok]
            out['z'] = pts[..., 2][ok]
            out['intensity'] = 50.0
            out['time'] = np.broadcast_to((toff * 1e6)[:, None], ok.shape)[ok]   # microseconds
            out['ring'] = np.broadcast_to(np.arange(N_RINGS, dtype=np.uint16)[None, :], ok.shape)[ok]
            m = PointCloud2()
            m.header.stamp = rospy.Time.from_sec(t0 + ts)
            m.header.frame_id = 'velodyne'
            m.height, m.width = 1, len(out)
            m.fields = fields
            m.is_bigendian = False
            m.point_step = 24
            m.row_step = 24 * len(out)
            m.is_dense = True
            m.data = out.tobytes()
            bag.write('/lidar/points', m, m.header.stamp)
            n_scans += 1
    with open(gt_path, 'w') as f:
        for t in np.arange(0, traj.duration, 0.01):
            pos, yaw, _ = traj.state(t)
            f.write('%.6f %.4f %.4f %.4f %.6f\n' % (t0 + t, pos[0, 0], pos[0, 1], pos[0, 2], yaw[0]))
    return n_scans


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--sessions', type=int, default=3)
    ap.add_argument('--cruise', type=float, default=40.0, help='seconds at cruise speed per session')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    boxes = make_world()
    rng = np.random.default_rng(1)
    starts = np.deg2rad([0.0, 120.0, 240.0, 60.0, 180.0])
    for k in range(args.sessions):
        traj = Trajectory(starts[k], t_cruise=args.cruise)
        t0 = 1.7e9 + 86400.0 * k
        n = write_session(os.path.join(args.out, 'session_%d.bag' % k),
                          os.path.join(args.out, 'gt_session%d.txt' % k), traj, t0, boxes, rng)
        print('[gen] session %d: start=%.0f deg, %.1f s, %d scans, path %.0f m' %
              (k, np.rad2deg(starts[k]), traj.duration, n, traj.ss[-1]), flush=True)


if __name__ == '__main__':
    main()
