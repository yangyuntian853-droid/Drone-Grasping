"""Calibrated visual observations from either a tag image or metric depth.

The tag route uses OpenCV's ArUco detector.
The estimator receives only pose measurements, never simulator coordinates.
"""
import cv2
import numpy as np
from .handeye import camera_point_to_base, rigid_transform

PAYLOAD_HALF_EXTENTS = (.065, .025, .065)
WRIST_DEPTH_RANGE = (.07, .50)


class TagCamera:
    def __init__(self, profile='fixed', spatial=False, pixel_noise_px=.2):
        self.spatial = spatial
        self.pixel_noise_px = pixel_noise_px
        self.profile = profile
        self.K = np.array([[620., 0, 320], [0, 620., 240], [0, 0, 1]])
        self.C = np.array([0., -2., 1.0])
        self.Rcw = np.array([[1., 0, 0], [0, 0, -1.], [0, 1., 0]])
        s = .18/2
        self.corners = np.array([[-s, 0, s], [s, 0, s], [s, 0, -s], [-s, 0, -s]])
        if profile == 'd405_wrist':
            # Nominal pinhole approximation, NOT factory D405 calibration.
            self.K = np.array([[640/(2*np.tan(np.deg2rad(87/2))), 0, 320],
                               [0, 480/(2*np.tan(np.deg2rad(58/2))), 240], [0, 0, 1.]])
            # 60 mm tag on the FRONT surface of the 130 x 50 x 130 mm box.
            self.corners = np.array([[-.03, -.025, .03], [.03, -.025, .03],
                                     [.03, -.025, -.03], [-.03, -.025, -.03]])
        if spatial:
            self.corners = np.array([[-.03,-.025,.03],[.03,-.025,.03],[.03,-.025,-.03],[-.03,-.025,-.03]])
        self.visibility_reason = 'not_sampled'
        self.last_depth = None
        self.depth_image = None
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.marker = cv2.aruco.generateImageMarker(dictionary, 0, 160)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        self.last_image = np.full((480, 640), 238, np.uint8)

    def set_pose(self, T_base_camera_capture):
        T = rigid_transform(T_base_camera_capture)
        self.C, self.Rcw = T[:3, 3].copy(), T[:3, :3].T.copy()

    def project(self, p, theta):
        if self.spatial:
            R = np.asarray(theta)
            center = np.asarray(p)
        else:
            c, s = np.cos(theta), np.sin(theta)
            R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
            center = np.array([p[0], 0., p[1]])
        world = self.corners@R.T+center
        camera = (world-self.C)@self.Rcw.T
        if np.any(camera[:, 2] <= 0):
            return world, camera, None
        projected = camera@self.K.T
        return world, camera, projected[:, :2]/projected[:, 2:]

    def visibility(self, p, theta):
        _, camera, uv = self.project(p, theta)
        if uv is None: return False, 'behind_camera'
        if self.profile == 'd405_wrist':
            if np.any(camera[:, 2] < .07) or np.any(camera[:, 2] > .50):
                return False, 'outside_depth_range'
            if np.any(uv < 8) or np.any(uv[:, 0] > 632) or np.any(uv[:, 1] > 472):
                return False, 'outside_fov'
        return True, 'visible'

    def visible_at_pose(self, p, theta, T_base_camera):
        C, Rcw = self.C.copy(), self.Rcw.copy()
        try:
            self.set_pose(T_base_camera)
            return self.visibility(p, theta)[0]
        finally:
            self.C, self.Rcw = C, Rcw

    def render(self, p, theta, rng, noise_m, hidden=False):
        image = np.full((480, 640), 238, np.uint8)
        self.depth_image = None
        visible, self.visibility_reason = self.visibility(p, theta)
        if hidden: self.visibility_reason = 'occluded_or_dropped'
        hidden = hidden or not visible
        if not hidden:
            _, camera, uv = self.project(p, theta)
            self.last_depth = float(np.mean(camera[:, 2]))
            if self.profile == 'd405_wrist':
                # Synthetic aligned depth of the tag plane. This is deliberately
                # not claimed to model D405 stereo matching/material artifacts.
                mask = np.zeros((480, 640), np.uint8)
                cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1)
                self.depth_image = np.where(mask, np.maximum(.001, self.last_depth +
                    rng.normal(0, max(noise_m, .001), mask.shape)), 0.)
            if self.spatial and self.profile == 'd405_wrist':
                # Intersect rectified camera rays with the actual tag plane.
                normal = np.cross(camera[1]-camera[0], camera[3]-camera[0])
                yy, xx = np.indices((480,640))
                rays = np.stack([(xx-self.K[0,2])/self.K[0,0], (yy-self.K[1,2])/self.K[1,1], np.ones_like(xx)], axis=-1)
                denom = rays@normal
                depth = (normal@camera[0])/np.where(abs(denom)>1e-9,denom,np.nan)
                self.depth_image = np.where(mask, depth+rng.normal(0,max(noise_m,.0003),depth.shape),0.)
            # RGB corner noise and depth noise have separate units in spatial mode.
            scale = 620/2 if self.profile == 'fixed' else self.K[0, 0]/self.last_depth
            uv += rng.normal(0, self.pixel_noise_px if self.spatial else noise_m*scale, (4, 2))
            H = cv2.getPerspectiveTransform(np.float32([[0,0],[159,0],[159,159],[0,159]]), uv.astype(np.float32))
            image = cv2.warpPerspective(self.marker, H, (640, 480), borderValue=238)
        self.last_image = image
        return image

    def detect(self, image, noise_m):
        corners, ids, _ = self.detector.detectMarkers(image)
        if ids is None or 0 not in ids:
            return None
        uv = corners[int(np.where(ids.flatten() == 0)[0][0])].reshape(4, 2).astype(float)
        ok, rvec, tvec = cv2.solvePnP(self.corners, uv, self.K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or tvec[2, 0] <= 0:
            return None
        reprojected, _ = cv2.projectPoints(self.corners, rvec, tvec, self.K, None)
        error = float(np.sqrt(np.mean((reprojected.reshape(4, 2)-uv)**2)))
        if error > 5:
            return None
        if self.profile == 'd405_wrist' and not .07 <= tvec[2, 0] <= .55:
            return None
        sigma = max(.004, noise_m, error*(2/620 if self.profile == 'fixed' else tvec[2, 0]/self.K[0, 0]))
        if self.spatial:
            sigma = max(.001, noise_m, error*tvec[2,0]/self.K[0,0])
        T = np.eye(4); T[:3, :3] = self.Rcw.T; T[:3, 3] = self.C
        center = tvec[:, 0]
        if self.profile == 'd405_wrist':
            if self.depth_image is None: return None
            # Projective tag centre (diagonal intersection), not corner average.
            H = cv2.getPerspectiveTransform(np.float32([[0,0],[1,0],[1,1],[0,1]]), uv.astype(np.float32))
            center_uv = cv2.perspectiveTransform(np.float32([[[.5,.5]]]), H)[0, 0]
            surface = robust_depth_point(self.depth_image, center_uv, self.K)
            if surface is None: return None
            rotation, _ = cv2.Rodrigues(rvec)
            if self.spatial:
                # Fit the RGB-D plane, avoiding single-planar-tag pose ambiguity.
                mask = np.zeros(self.depth_image.shape, np.uint8)
                cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1)
                mask = cv2.erode(mask, np.ones((5,5),np.uint8))
                yy, xx = np.where((mask > 0) & (self.depth_image > .07) & (self.depth_image < .5))
                if len(xx) < 40: return None
                stride = max(1,len(xx)//600)
                xx, yy = xx[::stride], yy[::stride]
                zz = self.depth_image[yy,xx]
                points = np.column_stack([(xx-self.K[0,2])*zz/self.K[0,0],(yy-self.K[1,2])*zz/self.K[1,1],zz])
                origin = np.mean(points,axis=0)
                normal = np.linalg.svd(points-origin,full_matrices=False)[2][-1]
                # Remove sparse depth points from other surfaces before deriving
                # the pad normal used by the approach controller.
                inliers = np.abs((points-origin)@normal) <= max(.003, 4*noise_m)
                if inliers.sum() < max(40, .75*len(points)):
                    return None
                if not inliers.all():
                    points = points[inliers]
                    origin = points.mean(axis=0)
                    normal = np.linalg.svd(points-origin,full_matrices=False)[2][-1]
                rays = np.column_stack([(uv[:,0]-self.K[0,2])/self.K[0,0],(uv[:,1]-self.K[1,2])/self.K[1,1],np.ones(4)])
                incidence = rays@normal
                if np.min(np.abs(incidence)) < .15 or np.any(incidence*incidence[0] <= 0):
                    return None
                lifted = rays*((normal@origin)/incidence)[:,None]
                x_axis = lifted[1]-lifted[0]; x_axis /= np.linalg.norm(x_axis)
                z_axis = lifted[0]-lifted[3]; z_axis -= x_axis*(z_axis@x_axis); z_axis /= np.linalg.norm(z_axis)
                rotation = np.column_stack([x_axis,np.cross(z_axis,x_axis),z_axis])
                ray = np.array([(center_uv[0]-self.K[0,2])/self.K[0,0],(center_uv[1]-self.K[1,2])/self.K[1,1],1.])
                surface = ray*(normal@origin)/(normal@ray)
                plane_error = np.sqrt(np.mean(((points-origin)@normal)**2))
                sigma = max(.001, plane_error/np.sqrt(len(points)), error*surface[2]/self.K[0,0])
            center = surface - rotation@np.array([0., -.025, 0.])
        world, cov = camera_point_to_base(center, np.eye(3)*sigma**2, T)
        if self.spatial:
            if self.profile != 'd405_wrist': rotation, _ = cv2.Rodrigues(rvec)
            return world, cov, self.Rcw.T@rotation, error
        return world[[0, 2]], cov[np.ix_([0, 2], [0, 2])], error

    def jpeg(self):
        return cv2.imencode('.jpg', self.last_image)[1].tobytes()


class DepthCamera:
    """Known box detector operating on rectified, metric depth, without tag pixels.

    The large face is identified from plane support and its 130 mm square outline.
    The suspension point disambiguates which of its edges is the top edge. The
    underside pad can then be inferred even if the camera cannot see it directly.
    """

    width, height = 320, 240

    def __init__(self, profile='d405_wrist', pivot=(0., 0., 1.7)):
        if profile != 'd405_wrist':
            raise ValueError('Depth camera requires the d405_wrist profile')
        fx = self.width/(2*np.tan(np.deg2rad(87/2)))
        fy = self.height/(2*np.tan(np.deg2rad(58/2)))
        self.K = np.array([[fx, 0, self.width/2], [0, fy, self.height/2], [0, 0, 1.]])
        self.C = np.zeros(3)
        self.Rcw = np.eye(3)
        self.pivot = np.asarray(pivot, dtype=float)
        self.visibility_reason = 'not_sampled'
        self.last_image = np.zeros((self.height, self.width), np.uint8)
        self.depth_image = None
        self.fit_error_m = None
        self.detection_reason = 'not_sampled'
        self.box_vertices = np.array([[x, y, z] for x in (-1, 1)
                                      for y in (-1, 1) for z in (-1, 1)])*PAYLOAD_HALF_EXTENTS
        # Fixed sampling makes plane fits and simulated regressions reproducible.
        self.plane_samples = np.random.default_rng(5).random((48, 3))

    def set_pose(self, T_base_camera_capture):
        T = rigid_transform(T_base_camera_capture)
        self.C, self.Rcw = T[:3, 3].copy(), T[:3, :3].T.copy()

    def visibility_points(self, position, rotation):
        """Samples on the camera-facing broad face for synthetic ray occlusion."""
        half_x, half_y, half_z = PAYLOAD_HALF_EXTENTS
        side = 1 if (self.C-position)@rotation[:, 1] > 0 else -1
        samples = np.array([[x, side*half_y, z] for x, z in (
            (0., 0.), (-.75*half_x, -.75*half_z), (.75*half_x, -.75*half_z),
            (-.75*half_x, .75*half_z), (.75*half_x, .75*half_z))])
        return samples@rotation.T+position

    def render(self, position, rotation, rng, noise_m, hidden=False):
        """Synthesize a box range image by ray intersection with all six faces."""
        depth = np.zeros((self.height, self.width), np.float32)
        self.depth_image = depth
        self.visibility_reason = 'occluded_or_dropped' if hidden else 'outside_depth_range_or_fov'
        if not hidden:
            vertices = (self.box_vertices@rotation.T+position-self.C)@self.Rcw.T
            if np.all(vertices[:, 2] > 0):
                uv = (vertices@self.K.T)[:, :2]/vertices[:, 2, None]
                u0, v0 = np.maximum(np.floor(uv.min(axis=0)).astype(int), 0)
                u1, v1 = np.minimum(np.ceil(uv.max(axis=0)).astype(int)+1, [self.width, self.height])
                if u0 < u1 and v0 < v1:
                    self.render_box_crop(depth, u0, v0, u1, v1, position, rotation, rng, noise_m)
        lo, hi = WRIST_DEPTH_RANGE
        self.last_image = np.where(depth > 0, np.clip(255*(hi-depth)/(hi-lo), 0, 255), 0).astype(np.uint8)
        return depth

    def render_box_crop(self, depth, u0, v0, u1, v1, position, rotation, rng, noise_m):
        v, u = np.mgrid[v0:v1, u0:u1]
        rays = np.stack(((u-self.K[0, 2])/self.K[0, 0],
                         (v-self.K[1, 2])/self.K[1, 1], np.ones_like(u)), axis=-1)
        directions = rays@(self.Rcw@rotation)
        origin = (self.C-position)@rotation
        half = np.asarray(PAYLOAD_HALF_EXTENTS)
        parallel = np.abs(directions) < 1e-9
        denominators = np.where(parallel, 1., directions)
        a = (-half-origin)/denominators
        b = (half-origin)/denominators
        lower = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=2)
        upper = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=2)
        intersects = ~np.any(parallel & (np.abs(origin) > half), axis=2)
        lo, hi = WRIST_DEPTH_RANGE
        hits = intersects & (upper >= lower) & (lower >= lo) & (lower <= hi)
        if np.any(hits):
            crop = depth[v0:v1, u0:u1]
            crop[hits] = lower[hits]+rng.normal(0., noise_m, int(hits.sum()))
            self.visibility_reason = 'visible'

    def detect(self, depth_m, noise_m):
        """Return center, covariance, canonical pad frame and plane RMSE (metres).

        Use intrinsics and camera pose for the same depth stream and capture time.
        A lookalike with identical geometry is not intrinsically identifiable.
        Multiple matching objects are rejected, as are unsupported/truncated fits.
        """
        self.fit_error_m = None
        self.detection_reason = 'insufficient_depth'
        depth = np.asarray(depth_m, dtype=np.float32)
        if depth.shape != (self.height, self.width):
            return None
        lo, hi = WRIST_DEPTH_RANGE
        valid = np.isfinite(depth) & (depth >= lo) & (depth <= hi)
        if valid.sum() < 100:
            return None
        # Break depth-discontinuous objects away from any in-range background.
        clean = np.where(valid, depth, 0.)
        jump = max(.018, 5*noise_m)
        horizontal = valid[:, 1:] & valid[:, :-1] & (np.abs(np.diff(clean, axis=1)) > jump)
        vertical = valid[1:, :] & valid[:-1, :] & (np.abs(np.diff(clean, axis=0)) > jump)
        valid[:, :-1] &= ~horizontal
        valid[:, 1:] &= ~horizontal
        valid[:-1, :] &= ~vertical
        valid[1:, :] &= ~vertical
        _, labels, stats, _ = cv2.connectedComponentsWithStats(valid.astype(np.uint8), connectivity=8)
        candidates = []
        self.detection_reason = 'no_supported_box_face'
        for label, (x, y, width, height, area) in enumerate(stats[1:], start=1):
            if (area < 100 or min(width, height) < 12 or x < 1 or y < 1
                    or x+width >= depth.shape[1] or y+height >= depth.shape[0]):
                continue
            v, u = np.nonzero(labels[y:y+height, x:x+width] == label)
            z = depth[v+y, u+x]
            median_z = np.median(z)
            projected_side = 2*PAYLOAD_HALF_EXTENTS[0]*np.sqrt(self.K[0, 0]*self.K[1, 1])/median_z
            if not .23*projected_side**2 <= area <= 2.8*projected_side**2:
                continue
            u, v = u+x, v+y
            points = np.column_stack(((u-self.K[0, 2])*z/self.K[0, 0],
                                      (v-self.K[1, 2])*z/self.K[1, 1], z))
            candidate = self.fit_box_face(points, noise_m)
            if candidate is not None:
                candidates.append(candidate)
                if len(candidates) > 1:
                    self.detection_reason = 'ambiguous_targets'
                    return None
        if not candidates:
            return None
        self.fit_error_m = candidates[0][3]
        self.detection_reason = 'valid_box_face'
        return candidates[0]

    def fit_box_face(self, points, noise_m):
        # Use modest, deterministic subsets for RANSAC and retain full contour
        # support for the final metric rectangle fit.
        sample = points[np.linspace(0, len(points)-1, min(len(points), 600), dtype=int)]
        triples = sample[(self.plane_samples*len(sample)).astype(int)]
        candidate_normals = np.cross(triples[:, 1]-triples[:, 0], triples[:, 2]-triples[:, 0])
        norm = np.linalg.norm(candidate_normals, axis=1)
        normals = candidate_normals[norm > .00015]/norm[norm > .00015, None]
        if not len(normals):
            return None
        anchors = triples[norm > .00015, 0]
        threshold = max(.0025, 2.5*noise_m)
        residual = np.abs(sample@normals.T-np.sum(anchors*normals, axis=1))
        best = np.argmax(np.sum(residual < threshold, axis=0))
        inliers = residual[:, best] < threshold
        if inliers.sum() < max(100, .45*len(sample)):
            return None
        fit_points = sample[inliers]
        origin = fit_points.mean(axis=0)
        _, _, axes = np.linalg.svd(fit_points-origin, full_matrices=False)
        inward = axes[-1]
        if inward@origin < 0:
            inward = -inward
        if inward@origin < .30*np.linalg.norm(origin):
            return None
        errors = (points-origin)@inward
        support = np.abs(errors) < threshold
        if support.sum() < max(100, .45*len(points)):
            return None
        fitted_points = points[support]-origin
        # Camera position is known relative to the suspension point at capture.
        up = (self.pivot-self.C)@self.Rcw.T-origin
        up -= inward*(inward@up)
        if np.linalg.norm(up) < .10:
            return None
        up /= np.linalg.norm(up)
        horizontal = np.cross(inward, up)
        basis = np.column_stack((horizontal, up))
        coords = (fitted_points@basis).astype(np.float32)
        rectangle = cv2.minAreaRect(coords)
        corners = cv2.boxPoints(rectangle)
        edges = corners[1:3]-corners[:2]
        lengths = np.linalg.norm(edges, axis=1)
        if np.any(lengths < .105) or np.any(lengths > .155):
            return None
        directions = edges/lengths[:, None]
        vertical = directions[np.argmax(np.abs(directions[:, 1]))]
        if abs(vertical[1]) < np.cos(np.deg2rad(33)):
            return None
        vertical *= np.sign(vertical[1])
        rectangle_basis = np.column_stack(([vertical[1], -vertical[0]], vertical))
        xy = coords@rectangle_basis
        lower, upper = np.percentile(xy, [.5, 99.5], axis=0)
        side_lengths = upper-lower
        if np.any(side_lengths < .103):
            return None
        grid = np.clip(((xy-lower)/side_lengths*5).astype(int), 0, 4)
        if np.unique(5*grid[:, 0]+grid[:, 1]).size < 22:
            return None
        front_center = origin+basis@rectangle_basis@((lower+upper)/2)
        center = front_center+PAYLOAD_HALF_EXTENTS[1]*inward
        normal = self.Rcw.T@basis@vertical
        # Keep the pad frame canonical when indistinguishable faces swap.
        x_axis = np.array([1., 0., 0.]) if abs(normal[0]) < .95 else np.array([0., 1., 0.])
        x_axis -= normal*(x_axis@normal)
        x_axis /= np.linalg.norm(x_axis)
        rotation = np.column_stack((x_axis, np.cross(normal, x_axis), normal))
        rmse = float(np.sqrt(np.mean(errors[support]**2)))
        if rmse > .006:
            return None
        sigma = max(.0015, rmse, .35*np.max(np.abs(side_lengths-2*PAYLOAD_HALF_EXTENTS[0])))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.Rcw.T, self.C
        center_world, covariance = camera_point_to_base(center, np.eye(3)*sigma**2, T)
        return center_world, covariance, rotation, rmse

    def jpeg(self):
        return cv2.imencode('.jpg', self.last_image)[1].tobytes()


def robust_depth_point(depth_m, uv, K, radius=3):
    """Aligned, rectified depth in metres; reject holes and mixed-depth edges.

    Caller must use the intrinsics of the SAME aligned image stream. The 7–50 cm
    gate is a conservative operating envelope, not a precision guarantee.
    """
    depth = np.asarray(depth_m)
    uv, K = np.asarray(uv, float), np.asarray(K, float)
    if depth.ndim != 2 or uv.shape != (2,) or not np.isfinite(uv).all(): return None
    if K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0: return None
    x, y = np.round(uv).astype(int)
    if x-radius < 0 or y-radius < 0 or x+radius >= depth.shape[1] or y+radius >= depth.shape[0]: return None
    patch = depth[y-radius:y+radius+1, x-radius:x+radius+1]
    valid = patch[np.isfinite(patch) & (patch >= .07) & (patch <= .50)]
    if valid.size < .7*patch.size: return None
    if np.percentile(valid, 90)-np.percentile(valid, 10) > .02: return None
    z = float(np.median(valid))
    return np.array([(uv[0]-K[0, 2])/K[0, 0]*z, (uv[1]-K[1, 2])/K[1, 1]*z, z])
