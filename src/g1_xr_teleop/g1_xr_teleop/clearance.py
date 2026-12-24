"""Fast distance from each arm to the body and to the other arm.

Links are convex hulls. The torso and pelvis are sliced into 4 cm slabs before the
hulls are built, so the waist and flanks keep their shape. Hulls contain the slab
geometry, so distances are not overestimated. Cables and covers are not modelled.
"""
from pathlib import Path

import numpy as np
import pinocchio as pin

from g1_changer_description import ARM_NAMES, SHARE, model_path

SIDES = ("left", "right")
STANCE = {"hip_pitch": -.24, "knee": .47, "ankle_pitch": -.28}
SLAB = .04


def _coal():
    try:
        import coal
    except ImportError:
        import hppfcl as coal
    return coal


def _triangles(mesh):
    v = np.array(mesh.vertices())
    t = np.array([[mesh.tri_indices(i)[k] for k in range(3)] for i in range(mesh.num_tris)])
    return v[t]


def _hull(points):
    from scipy.spatial import ConvexHull
    coal = _coal()
    hull = ConvexHull(points)
    index = -np.ones(len(points), dtype=int)
    index[hull.vertices] = np.arange(len(hull.vertices))
    vertices = coal.StdVec_Vec3s() if hasattr(coal, "StdVec_Vec3s") else coal.StdVec_Vec3f()
    for p in points[hull.vertices]:
        vertices.append(p)
    faces = coal.StdVec_Triangle()
    for f in hull.simplices:
        faces.append(coal.Triangle(*[int(index[i]) for i in f]))
    return coal.Convex(vertices, faces)


def _slabs(tri):
    low, high = tri[..., 2].min(), tri[..., 2].max()
    for a in np.arange(low, high, SLAB):
        b = min(a + SLAB, high)
        near = tri[(tri[..., 2].max(1) >= a) & (tri[..., 2].min(1) <= b)]
        points = [near[(near[..., 2] >= a) & (near[..., 2] <= b)]]
        for plane in (a, b):
            for i, j in ((0, 1), (1, 2), (2, 0)):
                p, q = near[:, i], near[:, j]
                cross = (p[:, 2] - plane) * (q[:, 2] - plane) < 0
                s = (plane - p[cross, 2]) / (q[cross, 2] - p[cross, 2])
                points.append(p[cross] + s[:, None] * (q[cross] - p[cross]))
        points = np.unique(np.concatenate(points).round(4), axis=0)
        if len(points) > 8 and np.ptp(points, axis=0).min() > 1e-3:
            yield points


class Clearance:
    def __init__(self, model):
        path = str(model_path(model))
        self.model = m = pin.buildModelFromUrdf(path)
        source = pin.buildGeomFromUrdf(m, path, pin.GeometryType.VISUAL,
                                       package_dirs=[str(Path(SHARE).parent)])
        self.geometry = pin.GeometryModel()
        arms, body = {s: [] for s in SIDES}, []
        for item in source.geometryObjects:
            joint = m.names[item.parentJoint]
            side = next((s for s in SIDES if joint.startswith(
                tuple(s + x for x in ("_shoulder_yaw", "_elbow", "_wrist", "_Dex")))), None)
            fixed = item.name.startswith(("torso", "pelvis"))
            if side is None and not fixed and not item.name.startswith("head") \
                    and "hip" not in joint and "knee" not in joint:
                continue
            tri = _triangles(item.geometry) * np.asarray(item.meshScale)
            parts = list(_slabs(tri)) if fixed else [np.unique(tri.reshape(-1, 3).round(4), axis=0)]
            for k, points in enumerate(parts):
                index = self.geometry.addGeometryObject(pin.GeometryObject(
                    f"{item.name}/{k}", item.parentJoint, item.placement, _hull(points)))
                (body if side is None else arms[side]).append(index)
        self.kind = []
        for s in SIDES:
            for i in arms[s]:
                for j in body:
                    self.geometry.addCollisionPair(pin.CollisionPair(i, j))
                    self.kind.append(SIDES.index(s))
        for i in arms["left"]:
            for j in arms["right"]:
                self.geometry.addCollisionPair(pin.CollisionPair(i, j))
                self.kind.append(2)
        self.kind = np.array(self.kind)
        self.data, self.geometry_data = m.createData(), self.geometry.createData()
        self.q = pin.neutral(m)
        for name in m.names[1:]:
            for key, value in STANCE.items():
                if key in name:
                    self.q[m.joints[m.getJointId(name)].idx_q] = value
            if "_Dex1_finger_joint" in name:
                # Always test with open jaws, the widest shape.
                k = m.joints[m.getJointId(name)].idx_q
                limits = (m.lowerPositionLimit[k], m.upperPositionLimit[k])
                self.q[k] = max(limits, key=abs)
        self.joints = [m.getJointId(n) for n in ARM_NAMES]
        self.index = [m.joints[j].idx_q for j in self.joints]
        # Which of the ten arm joints move each collision object.
        self.moves = np.array([[j in m.supports[o.parentJoint] for j in self.joints]
                               for o in self.geometry.geometryObjects])
        # Revolute axis in the joint frame, from the model itself.
        self.axes = [self._axis(m, j) for j in self.joints]
        self.first = np.array([p.first for p in self.geometry.collisionPairs])
        self.second = np.array([p.second for p in self.geometry.collisionPairs])

    @staticmethod
    def _axis(model, joint):
        data = model.createData()
        q, v = pin.neutral(model), np.zeros(model.nv)
        v[model.joints[joint].idx_v] = 1.
        pin.forwardKinematics(model, data, q, v)
        return np.array(data.v[joint].angular).round(9)

    def pairs(self, q):
        """Distance in metres of every pair."""
        self.q[self.index] = q
        pin.computeDistances(self.model, self.data, self.geometry, self.geometry_data, self.q)
        return np.array([r.min_distance for r in self.geometry_data.distanceResults])

    def gradient(self, k):
        """d(distance)/dq of pair k at the last evaluated pose, from its witness points."""
        result = self.geometry_data.distanceResults[int(k)]
        normal = np.asarray(result.normal).ravel()
        out = np.zeros(10)
        for obj, point, sign in ((self.first[k], result.getNearestPoint1(), -1.),
                                 (self.second[k], result.getNearestPoint2(), 1.)):
            for i in np.flatnonzero(self.moves[obj]):
                frame = self.data.oMi[self.joints[i]]
                axis = frame.rotation @ self.axes[i]
                out[i] += sign * normal @ np.cross(axis, np.asarray(point).ravel() - frame.translation)
        return out

    def name(self, k):
        return " and ".join(self.geometry.geometryObjects[int(i)].name.split("/")[0]
                            for i in (self.first[k], self.second[k]))

    def __call__(self, q):
        """Minimum distance in metres for the left and right arm, and the pair names."""
        d = self.pairs(q)
        out, names = [], []
        for side in (0, 1):
            candidates = np.where((self.kind == side) | (self.kind == 2), d, np.inf)
            k = int(np.argmin(candidates))
            out.append(float(candidates[k]))
            names.append(self.name(k))
        return out, names


class ClearanceGuard:
    """Keep each arm at least limit_m from the body and from the other arm.

    Each nearby pair may only close at a speed proportional to its remaining gap, so
    the arm brakes before the limit and then slides along it. All close pairs are
    handled together. A pair that starts below the limit, such as the gripper beside
    the hip, may not get closer than it was. The limit applies once it has opened.
    """
    SLACK = .003
    STEP = .16          # rad per cycle in open space
    NEAR_STEP = .02     # rad per cycle close to a limit. Larger steps made it chatter
    CLOSE = .012        # m beyond the limit that counts as close
    INFLUENCE = .08     # m beyond the limit where braking starts
    BRAKE = .25         # s time constant of the approach
    PAIRS = 12
    QUIET = 120         # Cycles without contact before the operator is told again
    AHEAD = 3.          # Cycles of present motion added to the measured pose
    LEAD = .6           # Share of the measured gap that the pending motion may use
    SMOOTH = .3         # Share of a new step taken near a limit. 1 is unfiltered

    def __init__(self, model, limit_m, period=1 / 60, brake=BRAKE):
        self.distance = Clearance(model)
        self.limit = float(limit_m)
        self.rate = period / brake
        self.reset()

    def reset(self):
        self.floor = None
        self.previous = None
        self.last_step = np.zeros(10)
        self.values = [None, None]
        self.active = [False, False]
        self.quiet = [self.QUIET, self.QUIET]
        self.message = ""
        self.was = (False, False)

    def apply(self, target, reference, enabled, measured=None, caps=(None, None)):
        """reference: pose the step starts from. measured: real pose, if different.
        caps: largest joint step per side, for example during a takeover.
        """
        self.message = ""
        enabled = tuple(bool(e) for e in enabled)
        q = np.array(reference, dtype=float)
        mask = np.repeat(enabled, 5).astype(float)
        if not any(enabled):
            self.reset()
            return list(target)
        real = gap = self.distance.pairs(q if measured is None else measured)
        lag_rows = []
        if measured is not None:
            # Joints lag the command and arrive at different times, so the arm can cut
            # a corner. Limit what each joint order could do from the measured pose.
            measured = np.asarray(measured, dtype=float)
            floor = np.minimum(self.limit, gap - self.SLACK) if self.floor is None else self.floor
            for k in np.argsort(gap - floor)[:self.PAIRS]:
                spare = gap[k] - floor[k]
                if spare < self.INFLUENCE:
                    g = self.distance.gradient(k) * mask
                    if g @ g > 1e-6:
                        lag_rows.append((g, self.LEAD * max(spare, -.02)))
            # The smaller of the two gaps decides how fast the command may close.
            if self.previous is not None:
                # A swinging arm carries on. Feedback may repeat, so keep the last motion.
                motion = measured - self.previous[0]
                if not motion.any():
                    motion = self.previous[1]
                self.previous = (measured, motion)
                ahead = measured + np.clip(self.AHEAD * motion, -.15, .15)
                gap = np.minimum(gap, self.distance.pairs(ahead))
            else:
                self.previous = (measured, np.zeros_like(measured))
            gap = np.minimum(gap, self.distance.pairs(q))
        kind = self.distance.kind
        self.values = [float(real[(kind == s) | (kind == 2)].min()) for s in (0, 1)]
        allowed = np.minimum(self.limit, gap - self.SLACK)
        if self.floor is None or enabled != self.was:
            self.floor = allowed
        else:
            self.floor = np.maximum(self.floor, allowed)
        self.was = enabled
        step = (np.asarray(target, dtype=float) - q) * mask
        wanted = step.copy()
        margin = gap - self.floor
        largest = [self.NEAR_STEP if margin[(kind == s) | (kind == 2)].min() < self.CLOSE else self.STEP
                   for s in (0, 1)]
        largest = [most if cap is None else min(most, cap) for most, cap in zip(largest, caps)]
        for part, most in zip((slice(0, 5), slice(5, 10)), largest):
            step[part] *= min(1., most / max(np.max(np.abs(step[part])), 1e-9))
        near = np.argsort(margin)[:self.PAIRS]
        near = [k for k in near if margin[k] < self.INFLUENCE]
        rows = []
        for k in near:
            g = self.distance.gradient(k) * mask
            if g @ g > 1e-6:
                # Never demand a retreat faster than the brake either.
                rows.append((k, g, g @ g, -self.rate * max(margin[k], -.02)))
        before = step.copy()
        for _ in range(20):
            worst = 0.
            for _, g, norm, least in rows:
                missing = least - g @ step
                if missing > 1e-6:
                    step = step + g * missing / norm
                    worst = max(worst, missing)
            for g, spare in lag_rows:
                # Only the closing joints count. Opening joints may arrive late.
                pending = q + step - measured
                closing = np.where(g * pending < 0, g, 0.)
                missing = -spare - closing @ pending
                norm = closing @ closing
                if missing > 1e-6 and norm > 1e-6:
                    step = step + closing * missing / norm
                    worst = max(worst, missing)
            if worst < 1e-5:
                break
        limited = [bool(np.max(np.abs((step - before)[p])) > 2e-3) for p in (slice(0, 5), slice(5, 10))]
        for part, most in zip((slice(0, 5), slice(5, 10)), largest):
            step[part] *= min(1., most / max(np.max(np.abs(step[part])), 1e-9))
        # The linear model can fail near edges. Check the real geometry before use.
        start = self.distance.pairs(q)
        # The nearest points jump between edges, and each jump turns the slide direction.
        # Average the steps near a limit, as long as the averaged step is safe as well.
        close = np.repeat([margin[(kind == s) | (kind == 2)].min() < self.CLOSE for s in (0, 1)], 5)
        mixed = np.where(close, self.last_step + self.SMOOTH * (step - self.last_step), step) * mask
        after = self.distance.pairs(q + mixed)
        if not np.any((after < self.floor - .002) & (after < np.minimum(start, real) - 5e-4)):
            step = mixed
        for scale in (1., .5, .25, 0.):
            after = self.distance.pairs(q + scale * step)
            if scale == 0. or not np.any((after < self.floor - .002) & (after < np.minimum(start, real) - 5e-4)):
                break
        step = scale * step
        self.last_step = step
        for s, part in enumerate((slice(0, 5), slice(5, 10))):
            limited[s] = enabled[s] and (limited[s] or scale < 1.) and bool(
                np.max(np.abs(wanted[part])) > 5e-3)
            self.quiet[s] = self.quiet[s] + 1
            if limited[s] and self.quiet[s] < self.QUIET:
                self.quiet[s] = 0
            elif limited[s] and not self.message:
                choice = [k for k in near if kind[k] in (s, 2)]
                if choice and real[choice[0]] < self.limit + .02:
                    self.message = (f"{SIDES[s]} arm kept {max(0., real[choice[0]]) * 1000:.0f} mm from contact: "
                                    f"{self.distance.name(choice[0])}. Move that hand away")
                    self.quiet[s] = 0
                else:
                    limited[s] = False
            self.active[s] = limited[s]
        if not near and not lag_rows and np.allclose(step, wanted):
            return [float(v) for v in target]
        out = np.array(target, dtype=float)
        return np.where(mask > 0, q + step, out).tolist()
