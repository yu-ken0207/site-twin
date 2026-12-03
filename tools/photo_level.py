"""A piece seen in one of the robot's photos, as a camera looking straight and level at it would see it: the lens's
distortion undone, the view turned to the piece. Only where the piece lies within what the lens's formula holds for."""
import math, numpy as np, cv2
def level(img, cam, shot, at, half, high, out=(700, 1050), fill=0.40):
    K = np.array(cam["K"], float).reshape(3, 3); D = np.array(cam["D"], float); c, sn = math.cos(shot["yaw"]), math.sin(shot["yaw"])
    pts = np.array([(at[0] + a, at[1] + b, z) for a in (-half, half) for b in (-half, half) for z in (0.0, high)] + [(at[0], at[1], high / 2)])
    ahead = c * (pts[:, 0] - shot["x"]) + sn * (pts[:, 1] - shot["y"]); left = -sn * (pts[:, 0] - shot["x"]) + c * (pts[:, 1] - shot["y"]); up = pts[:, 2] - cam["z"]
    rays = np.column_stack((-left, -up, ahead)); rays /= np.linalg.norm(rays, axis=1, keepdims=True)  # in the camera's frame (it is level)
    z = rays[-1]; x = np.cross([0.0, 1.0, 0.0], z); x /= np.linalg.norm(x); y = np.cross(z, x); R = np.vstack((x, y, z))
    v = rays[:-1] @ R.T; ang = np.abs(v[:, :2] / v[:, 2:3]).max(axis=0)
    OW, OH = out; f = fill * min(OW / ang[0], OH / ang[1])
    u, w = np.meshgrid(np.arange(OW) + 0.5, np.arange(OH) + 0.5)
    d = np.stack(((u - OW / 2) / f, (w - OH / 2) / f, np.ones_like(u)), -1) @ R
    ok = (np.hypot(d[..., 0], d[..., 1]) / np.maximum(d[..., 2], 1e-6)) < 0.8  # beyond that the formula folds back
    p, _ = cv2.projectPoints(d.reshape(-1, 3), np.zeros(3), np.zeros(3), K, D); m = p.reshape(OH, OW, 2).astype(np.float32)
    got = cv2.remap(img, m[..., 0], m[..., 1], cv2.INTER_LANCZOS4, borderMode=cv2.BORDER_CONSTANT, borderValue=(128, 128, 128))
    got[~ok] = (128, 128, 128)
    return got
