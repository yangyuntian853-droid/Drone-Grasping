"""Synthetic calibrated camera -> OpenCV AprilTag dictionary detector -> PnP.

This is OpenCV's ArUco detector, NOT the AprilTag 3 native implementation.
The estimator receives only pose measurements, never simulator coordinates.
"""
import cv2
import numpy as np
from .handeye import camera_point_to_base, rigid_transform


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
