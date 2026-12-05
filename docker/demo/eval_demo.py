#!/usr/bin/env python3
"""Evaluate the final Chain-SLAM multi-session map of the synthetic demo.

Reads <map>/transformations.pcd (keyframe poses + timestamps, all sessions in
one frame), <map>/scene_index_map.txt, <map>/loop_closures.txt and the
ground-truth files written by make_synthetic_bags.py. Computes the absolute
trajectory error (ATE) after ONE rigid SE(3) alignment over all sessions, so a
session that was not merged into the common frame shows up as a large error.
"""
import argparse, glob, os, re, sys
import numpy as np

PCD_TYPES = {('F', 4): '<f4', ('F', 8): '<f8', ('I', 4): '<i4', ('U', 4): '<u4',
             ('I', 2): '<i2', ('U', 2): '<u2', ('I', 1): 'i1', ('U', 1): 'u1'}


def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            k, *v = line.split()
            hdr[k] = v
            if k == 'DATA':
                break
        assert hdr['DATA'][0] == 'binary', hdr['DATA']
        names, fmts = [], []
        for n, s, t, c in zip(hdr['FIELDS'], hdr['SIZE'], hdr['TYPE'], hdr['COUNT']):
            for j in range(int(c)):
                names.append(n if int(c) == 1 else '%s_%d' % (n, j))
                fmts.append(PCD_TYPES[(t, int(s))])
        names = [n if n != '_' else '_pad%d' % i for i, n in enumerate(names)]
        dt = np.dtype({'names': names, 'formats': fmts})
        npts = int(hdr['POINTS'][0])
        return np.frombuffer(f.read(dt.itemsize * npts), dtype=dt, count=npts)


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, S, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    return R, mu_d - R @ mu_s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--logs', required=True)
    ap.add_argument('--sessions', type=int, default=3)
    ap.add_argument('--max_ate', type=float, default=1.0)
    a = ap.parse_args()

    ok = True
    def check(cond, msg):
        nonlocal ok
        print('[demo] %s %s' % ('ok  ' if cond else 'FAIL', msg))
        ok = ok and bool(cond)

    tf = os.path.join(a.map, 'transformations.pcd')
    if not os.path.exists(tf):
        print('[demo] FAIL: %s missing' % tf)
        print('[demo] RESULT: FAIL')
        return 1
    kf = read_pcd(tf)
    scenes = [l.split() for l in open(os.path.join(a.map, 'scene_index_map.txt')) if l.strip()]
    loops = [l.split() for l in open(os.path.join(a.map, 'loop_closures.txt')) if l.strip()]
    print('[demo] final map: %d keyframes, %d scenes, %d loop-closure edges (direct + chained)'
          % (len(kf), len(scenes), len(loops)))
    for s in scenes:
        print('[demo]   scene %s  keyframes %s' % (s[1], s[0]))
    check(len(scenes) == a.sessions, 'all %d sessions present in the scene index' % a.sessions)

    gt = np.concatenate([np.loadtxt(p) for p in sorted(glob.glob(os.path.join(a.gt, 'gt_session*.txt')))])
    gt = gt[np.argsort(gt[:, 0])]
    t = kf['time'].astype(np.float64)
    est = np.stack([kf['x'], kf['y'], kf['z']], 1).astype(np.float64)
    gidx = np.clip(np.searchsorted(gt[:, 0], t), 0, len(gt) - 1)
    valid = np.abs(gt[gidx, 0] - t) < 0.02
    check(valid.all(), 'every keyframe timestamp matches a ground-truth sample (%d/%d)' % (valid.sum(), len(t)))
    R, tr = umeyama(est[valid], gt[gidx[valid], 1:4])
    err = np.linalg.norm((est[valid] @ R.T + tr) - gt[gidx[valid], 1:4], axis=1)
    rmse = float(np.sqrt((err ** 2).mean()))
    sess = np.zeros(len(t), int)
    for k, s in enumerate(scenes):
        lo, hi = map(int, s[0].split('-'))
        sess[lo:hi + 1] = k
    for k in range(len(scenes)):
        m = sess[valid] == k
        if m.any():
            print('[demo]   session %d: %3d keyframes, ATE RMSE %.3f m, max %.3f m'
                  % (k, m.sum(), np.sqrt((err[m] ** 2).mean()), err[m].max()))
    print('[demo] multi-session ATE RMSE (single SE3 alignment over all sessions): %.3f m (max %.3f m)'
          % (rmse, err.max()))

    merges, direct, chained = [], [], []
    for k in range(a.sessions):
        log = open(os.path.join(a.logs, 'session_%d.log' % k), errors='replace').read()
        merges.append(log.count('[GPS_MAP_MERGE] Applied'))
        direct.append(len(re.findall(r'\[LOOP_CLOSURE\] Direct', log)))
        chained.append(len(re.findall(r'\[LOOP_CLOSURE\] Chained', log)))
    print('[demo] per-session map merges %s, direct closures %s, chained closures %s' % (merges, direct, chained))
    check(all(m >= 1 for m in merges[1:]), 'GPS-triggered FPFH/RANSAC map merge applied in every session after the first')
    check(sum(chained) >= 1, 'chained loop closures were added (%d)' % sum(chained))
    check(rmse < a.max_ate, 'multi-session ATE RMSE %.3f m < %.1f m' % (rmse, a.max_ate))
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
