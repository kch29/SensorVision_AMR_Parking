"""Straighten a finished mapping drive and draw the map. Pure logic, no ROS.

slam_toolbox places one scan after the other, in steps of 0.2 degrees, so small errors add up along the
75 m aisles. Here all robot positions of the drive are improved together until the scans fit each other
and the wheel odometry (least squares over all positions, scan points against the lines seen by others).
"""
import numpy as np

STEP, TURN = .5, .15        # a scan is kept after this much driving (m) or turning (rad)
REACH = (1.0, .8, .6, .4, .3, .2, .15, .15)     # how far apart two views of a surface may be, per round
VIEW = 16.                  # scans taken this close together see common surfaces
PARTNERS = 16               # scans compared with each scan
POINTS = 160                # points used per scan
POINT_ERROR = .10           # m; larger than the LiDAR noise because neighbouring points share their errors
BODY = (1.06, .56)          # half length and half width of the robot, m
FREE, OCCUPIED, UNKNOWN = 0, 100, -1


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def between(a, b):
    """Pose b seen from pose a (N x 3 arrays of x, y, heading)."""
    d, c, s = b - a, np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1], wrap(d[..., 2])], -1)


def place(points, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return points @ np.array(((c, s), (-s, c)), points.dtype) + pose[:2].astype(points.dtype)


class Drive:
    """Collects the scans of a drive with the odometry and SLAM position of the robot."""

    def __init__(self):
        self.points, self.odometry, self.slam = [], [], []

    def add(self, points, odometry, slam):
        """points: N x 2 in base_link, positions: x, y, heading. Returns True if the scan was kept."""
        if self.odometry:
            move = between(np.array(self.odometry[-1]), np.array(odometry))
            if np.hypot(*move[:2]) < STEP and abs(move[2]) < TURN:
                return False
        self.points.append(np.asarray(points, np.float32))
        self.odometry.append(tuple(odometry))
        self.slam.append(tuple(slam))
        return True

    def save(self, path):
        np.savez_compressed(path, points=np.concatenate(self.points), sizes=[len(p) for p in self.points],
                            odometry=self.odometry, slam=self.slam)

    @classmethod
    def load(cls, path):
        d, f = cls(), np.load(path)
        d.points = np.split(f['points'], np.cumsum(f['sizes'])[:-1])
        d.odometry, d.slam = f['odometry'], f['slam']
        return d


def surfaces(points):
    """Direction across the surface at every point; nan where neighbours do not form a line."""
    out = np.full_like(points, np.nan)
    if len(points) < 5:
        return out
    group = np.stack([np.roll(points, k, 0) for k in (-2, -1, 0, 1, 2)], 1)
    wide = np.linalg.norm(group - points[:, None], axis=2).max(1)
    c = group - group.mean(1, keepdims=True)
    size, axes = np.linalg.eigh(np.einsum('nki,nkj->nij', c, c))
    line = (wide < .8) & (size[:, 0] < 5 * .02 ** 2) & (size[:, 1] > 9 * size[:, 0])
    out[line] = axes[line][:, :, 0]
    return out


def refine(drive, start):
    """Positions of all kept scans in the frame in which the first one is `start`."""
    odometry = np.array(drive.odometry, float)
    pose = np.array(drive.slam, float)
    first = between(pose[0], pose)              # SLAM positions relative to the first scan
    c, s = np.cos(start[2]), np.sin(start[2])
    pose = np.stack([start[0] + c * first[:, 0] - s * first[:, 1], start[1] + s * first[:, 0] + c * first[:, 1],
                     start[2] + first[:, 2]], 1)
    n = len(pose)
    rng = np.random.default_rng(0)
    points, across = np.zeros((n, POINTS, 2)), np.zeros((n, POINTS, 2))
    used = np.zeros((n, POINTS), bool)
    for i, p in enumerate(drive.points):
        a = surfaces(p)
        k = np.flatnonzero(~np.isnan(a[:, 0]))
        if len(k) > POINTS:
            k = np.sort(rng.choice(k, POINTS, replace=False))
        points[i, :len(k)], across[i, :len(k)], used[i, :len(k)] = p[k], a[k], True
    moved = between(odometry[:-1], odometry[1:])
    length, turned = np.hypot(moved[:, 0], moved[:, 1]), np.abs(moved[:, 2])
    # Wheel odometry: very good straight on, a few percent wrong while turning
    trust = 1 / np.stack([.002 + .004 * length, .002 + .004 * length + .02 * turned, .0004 + .04 * turned], 1)

    pairs = []
    for i in range(n):
        near = np.flatnonzero(np.hypot(*(pose[:, :2] - pose[i, :2]).T) < VIEW)
        near = near[np.abs(near - i) > 1]
        pairs += [(i, j) for j in rng.choice(near, min(PARTNERS, len(near)), replace=False)]
    pairs = np.array(pairs)

    for reach in REACH:
        H, g = np.zeros((n, n, 3, 3)), np.zeros((n, 3))
        c, s = np.cos(pose[:, 2]), np.sin(pose[:, 2])
        turn = np.stack([np.stack([c, s], 1), np.stack([-s, c], 1)], 1)     # for row vectors
        world, side = points @ turn + pose[:, None, :2], across @ turn
        for part in np.array_split(pairs, max(1, len(pairs) // 128)):
            i, j = part.T
            # nearest point of scan j for every point of scan i
            u = (world[i] - pose[i, None, :2]).astype(np.float32)
            v = (world[j] - pose[i, None, :2]).astype(np.float32)
            d = (u ** 2).sum(2)[:, :, None] + (v ** 2).sum(2)[:, None] - 2 * u @ v.transpose(0, 2, 1)
            d[~np.broadcast_to(used[j][:, None], d.shape)] = np.inf
            k = d.argmin(2)
            row = np.arange(len(part))[:, None]
            p, q, m = world[i], world[j][row, k], side[j][row, k]
            ok = used[i] & (((p - q) ** 2).sum(2) < reach ** 2)
            ok &= np.abs((side[i] * m).sum(2)) > .9         # surfaces with the same direction
            e = ((p - q) * m).sum(2)
            w = ok / (1 + (e / (reach / 3)) ** 2) ** 2 / POINT_ERROR ** 2 / PARTNERS
            a, b = p - pose[i, None, :2], p - pose[j, None, :2]
            Ji = np.stack([m[..., 0], m[..., 1], a[..., 0] * m[..., 1] - a[..., 1] * m[..., 0]], 2)
            # turning scan j also turns its surface direction, hence p and not q
            Jj = -np.stack([m[..., 0], m[..., 1], b[..., 0] * m[..., 1] - b[..., 1] * m[..., 0]], 2)
            wi, wj = (Ji * w[..., None]).transpose(0, 2, 1), (Jj * w[..., None]).transpose(0, 2, 1)
            for at, block in (((i, i), wi @ Ji), ((j, j), wj @ Jj), ((i, j), wi @ Jj), ((j, i), wj @ Ji)):
                np.add.at(H, at, block)
            np.add.at(g, i, (wi @ e[..., None])[..., 0])
            np.add.at(g, j, (wj @ e[..., None])[..., 0])
        e = between(pose[:-1], pose[1:]) - moved
        e[:, 2] = wrap(e[:, 2])
        for i in range(n - 1):
            c, s = np.cos(pose[i, 2]), np.sin(pose[i, 2])
            dx, dy = pose[i + 1, :2] - pose[i, :2]
            A = np.array(((-c, -s, -s * dx + c * dy), (s, -c, -c * dx - s * dy), (0, 0, -1)))
            B = np.array(((c, s, 0), (-s, c, 0), (0, 0, 1)))
            A, B, r = A * trust[i][:, None], B * trust[i][:, None], e[i] * trust[i]
            H[i, i] += A.T @ A
            H[i + 1, i + 1] += B.T @ B
            H[i, i + 1] += A.T @ B
            H[i + 1, i] += B.T @ A
            g[i] += A.T @ r
            g[i + 1] += B.T @ r
        H[0, 0] += 1e8 * np.eye(3)      # the first position stays
        pose = pose - np.linalg.solve(H.transpose(0, 2, 1, 3).reshape(3 * n, 3 * n), g.ravel()).reshape(n, 3)
    return pose


def draw(drive, pose, resolution=.05, margin=1.):
    """Occupancy grid (row = y) and the position of its lower left corner."""
    world = [place(p, q) for p, q in zip(drive.points, pose)]
    every = np.concatenate(world)
    low = np.floor((every.min(0) - margin) / resolution) * resolution
    nx, ny = np.ceil((every.max(0) + margin - low) / resolution).astype(int)

    def count(xy):
        k = np.floor((xy - low) / resolution).astype(int)
        return np.bincount(k[:, 1] * nx + k[:, 0], minlength=nx * ny)

    hits, passes = count(every), np.zeros(nx * ny, int)
    along = np.arange(.3, 20, resolution)
    # Where the robot itself drove is free, also where no ray came back
    body = np.stack(np.meshgrid(np.arange(-BODY[0], BODY[0], .04), np.arange(-BODY[1], BODY[1], .04)), -1).reshape(-1, 2)
    for p, q in zip(world, pose):
        ray = p - q[:2]
        far = np.hypot(*ray.T)
        i, k = np.nonzero(along[None] < far[:, None] - 1.5 * resolution)
        passes += count(place(body, q)) > 0
        passes += count(q[:2] + ray[i] / far[i, None] * along[k, None]) > 0     # once per scan
    grid = np.full(nx * ny, UNKNOWN, np.int8)
    grid[passes > 0] = FREE
    grid[(hits >= 2) & (hits > .25 * passes)] = OCCUPIED
    return grid.reshape(ny, nx), low
