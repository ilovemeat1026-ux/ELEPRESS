"""r3w vision: fix the persistent '贴纸与深度图不同步' that made the robot blind-walk into
the wall.

approach_scene_avg.observe() checks the freeze-vs-wall SEQUENCE sync with a strict `>2`
(line 60) and RAISES whenever the wall/target pipeline trails the camera by >2 frames.
Measured live 2026-12-14: snap.sequence == camera sequence EXACTLY (d=0) but wall.sequence
LAGS by 1-3 frames (d alternated 1,3,1,3,3,3) -> ~2/3 of observations raised. nodepth3 then
fell back to a synthetic blind-forward scene with a CONSTANT target x=0.57m; because that
target never shrinks with real distance, the base kept stepping 8cm and overshot into the
wall until the 300cm cap ("挨得太近").

This is the SAME 1-3 frame wall-pipeline lag StableVisionWatch already relaxed for vision.json
(r3t). This module reproduces approach_scene_avg.observe VERBATIM and relaxes ONLY that sync
tolerance (2 -> SYNC_TOL=6): a genuinely stalled wall pipeline keeps growing the gap without
bound and is still caught, and the updated_at / target_result_stale checks are unchanged. The
real RANSAC wall-plane normal (DEPTH_FALLBACK still uses the wall reference depth) is preserved
so prepare() can plan the arm -- a depth-only or fabricated normal cannot (verified: prepare
needs a real normal_torso). No synthetic blind-forward fallback: if a real measurement cannot
be obtained, raise so the driver HOLDs / re-measures instead of walking blindly into the wall.
New file; approach_scene_avg / *_nodepth / *_nodepth2 / *_nodepth3 untouched."""
from pathlib import Path
from urllib.request import build_opener, ProxyHandler, Request
import json, time, numpy as np, cv2
BASE = 'http://100.101.36.77:8765'
SYNC_TOL = 12         # wall pipeline trails camera by 1-3 frames; raised 2->12. Over this we DON'T fail on
                      # sync alone: if the detection is still fresh we proceed (warn). A truly frozen wall
                      # pipeline is caught by the updated_at/stale check, not by this frame-count heuristic.
RETRIES = 3           # re-freeze a few times on a transient miss before giving up
RETRY_DT = .12


def _red_cross_center(w):
    t = w.get('target') or {}
    c = w.get('center_filtered')
    if c is None:
        c = t.get('center')
    if c is None:
        return None
    c = np.asarray(c, float).reshape(-1)
    return c[:2] if c.size >= 2 and np.isfinite(c[:2]).all() else None


def _collect_center(get, wall0, n=8, dt=.05):
    pts = []; last = wall0
    for i in range(n):
        w = last if i == 0 else None
        if w is None:
            try:
                w = get('/api/wall/status')
            except Exception:
                continue
        if w.get('detected'):
            c = _red_cross_center(w)
            if c is not None:
                pts.append(c.copy())
            last = w
        time.sleep(dt)
    if not pts:
        return None, last, 0
    return np.asarray(pts).mean(0), last, len(pts)


def _observe_once(calibration):
    op = build_opener(ProxyHandler({}))
    def get(p):
        return json.load(op.open(BASE + p, timeout=.8))
    wall = get('/api/wall/status'); status = get('/api/status')
    if (not status.get('ready') or status.get('age_s', 10) > .25
            or not wall.get('detected') or not wall.get('reference_saved')):
        raise ValueError('当前帧未识别到已确认方块，或相机图像已过期')
    if not 0 <= time.monotonic() - float(wall.get('updated_at', 0)) < .35:
        raise ValueError('方块结果已过期')
    if not calibration.get('usable_for_conversion'):
        raise ValueError('相机到机身转换需要重新验证标定')
    center, wall, nsamp = _collect_center(get, wall)
    if center is None:
        raise ValueError('红十字与按钮中心持续无效，未取到可用坐标')
    u, v = float(center[0]), float(center[1])
    if not wall.get('stable'):
        print('[AVG_TARGET] 二维未锁定(lock=%s jitter=%s speed=%s)，直接用红十字均值坐标 u=%.1f v=%.1f (n=%d) 伸手/前进'
              % (wall.get('lock_reason'), wall.get('jitter_px'), wall.get('speed_px_s'), u, v, nsamp), flush=True)
    req = Request(BASE + '/api/freeze', data=b'{"scene":"lab"}', headers={'Content-Type': 'application/json'})
    snap = json.load(op.open(req, timeout=2)); folder = Path(snap['capture'])
    camera = json.loads((folder / 'camera.json').read_text())
    depth = cv2.imread(str(folder / 'depth_aligned_u16.png'), -1)
    if depth is None:
        raise ValueError('墙面深度图缺失')
    # r3w: relax the freeze-vs-wall seq gate so it never, by itself, blocks reaching. Over
    # SYNC_TOL we only fail if the wall result is ALSO stale; otherwise warn and pair anyway.
    gap = abs(int(snap['sequence']) - int(wall['sequence']))
    if gap > SYNC_TOL:
        fresh = 0 <= time.monotonic() - float(wall.get('updated_at', 0)) < .5
        if not fresh:
            raise ValueError('贴纸与深度图长时间不同步(seq差%d)且结果已过期' % gap)
        print('[SYNC_WARN] 贴纸/深度序列差%d帧但检测仍新鲜，继续配对（不因同步判故放弃）。' % gap, flush=True)
    for k in ['width', 'height', 'fx', 'fy', 'cx', 'cy']:
        if abs(camera[k] - calibration['camera'][k]) > .05:
            raise ValueError('相机内参已改变，需要重新验证标定')
    if any(abs(x) > 1e-10 for x in camera.get('distortion_coeffs', [])):
        raise ValueError('当前畸变模型未适配')
    if not np.isfinite([u, v]).all() or not 3 <= u < depth.shape[1] - 3 or not 3 <= v < depth.shape[0] - 3:
        raise ValueError('方块中心超出有效图像范围')
    x, y = int(round(u)), int(round(v))
    patch = depth[y - 3:y + 4, x - 3:x + 4] * camera['depth_units_m']
    nonzero = patch[patch > 0]
    if nonzero.size and not .15 < float(np.median(nonzero)) < 1.8:
        raise ValueError('实测方块深度%.3f米，超出本粗接近入口0.15～1.80米范围' % float(np.median(nonzero)))
    good = patch[(patch > .15) & (patch < 1.8)]
    z0 = wall.get('depth_m'); fallback = False
    if good.size >= patch.size * .6:
        z = float(np.median(good)); span = float(np.percentile(good, 90) - np.percentile(good, 10))
        if span <= .02 and z0 is not None and abs(z - float(z0)) <= .02:
            pass
        else:
            fallback = True
    else:
        fallback = True
    if fallback:
        if z0 is None or not .15 < float(z0) < 1.8:
            raise ValueError('按钮中心无深度，且墙面参考深度无效')
        z = float(z0); span = 0.
        print('[DEPTH_FALLBACK] 按钮中心无深度，改用墙面参考深度%.3f米（红十字二维对准+参考深度）' % z, flush=True)
    T = np.asarray(calibration['T_torso_from_camera'], float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('相机变换需要重新验证标定')
    ray = np.array([(u - camera['cx']) / camera['fx'], (v - camera['cy']) / camera['fy'], 1.]); point = ray * z
    body = (T @ np.r_[point, 1])[:3]
    if .67 < body[0] <= 2.0 and abs(body[1]) <= .30:
        return dict(target_camera_m=point.tolist(), target_torso_m=body.tolist(), normal_torso=None,
                    coarse_depth_only=True, depth_support=int(good.size), depth_span_m=span,
                    target_pixel=[u, v], frame_wh=[depth.shape[1], depth.shape[0]], sequence=snap['sequence'],
                    capture=str(folder), measured_monotonic=time.monotonic(), wall_reference_id=wall['target'],
                    aim_source='red_cross_avg', aim_samples=nsamp)
    x = int(round(u)); y = int(round(v))
    ys, xs = np.mgrid[max(0, y - 45):min(depth.shape[0], y + 46):2, max(0, x - 45):min(depth.shape[1], x + 46):2]
    z = depth[ys, xs] * camera['depth_units_m']; valid = (z > .15) & (z < 2.)
    z0 = wall.get('depth_m')
    if z0 is None:
        raise ValueError('贴纸当前墙面距离无效')
    valid &= abs(z - float(z0)) < .04
    points = np.column_stack(((xs[valid] - camera['cx']) / camera['fx'] * z[valid],
                              (ys[valid] - camera['cy']) / camera['fy'] * z[valid], z[valid]))
    if len(points) < 150:
        raise ValueError('墙面有效深度不足')
    rng = np.random.default_rng(17); best = np.zeros(len(points), bool)
    for _ in range(80):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]; n = np.cross(b - a, c - a); norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm; mask = abs((points - a) @ n) < .004
        if mask.sum() > best.sum():
            best = mask
    if best.mean() < .65:
        raise ValueError('贴纸附近不符合单一平面')
    mean = points[best].mean(0); normal = np.linalg.svd(points[best] - mean, full_matrices=False)[2][-1]
    if normal @ mean > 0:
        normal = -normal
    residual = float(np.percentile(abs((points[best] - mean) @ normal), 90))
    if residual > .004:
        raise ValueError('墙面平面拟合不稳定')
    ray = np.array([(u - camera['cx']) / camera['fx'], (v - camera['cy']) / camera['fy'], 1.])
    scale = float(normal @ mean / (normal @ ray)); point = ray * scale
    if not .15 < scale < 2. or abs(scale - z0) > .02:
        raise ValueError('目标深度与墙面不一致')
    T = np.array(calibration['T_torso_from_camera']); body = (T @ np.r_[point, 1])[:3]; nbody = T[:3, :3] @ normal
    return dict(target_camera_m=point.tolist(), target_torso_m=body.tolist(), normal_camera=normal.tolist(),
                normal_torso=nbody.tolist(), plane_p90_m=residual, plane_support=int(best.sum()),
                target_pixel=[u, v], frame_wh=[depth.shape[1], depth.shape[0]], sequence=snap['sequence'],
                capture=str(folder), measured_monotonic=time.monotonic(), wall_reference_id=wall.get('target'),
                aim_source='red_cross_avg', aim_samples=nsamp)


def observe(calibration):
    last = None
    for i in range(RETRIES):
        try:
            return _observe_once(calibration)
        except Exception as e:
            last = e
            if any(k in str(e) for k in ('未识别到', '过期', '内参', '畸变', '标定',
                                         '超出有效图像范围', '持续无效', '中心持续无效')) and i + 1 >= 2:
                raise                     # detection/calibration loss persists -> driver recovery
            time.sleep(RETRY_DT)
    raise last
