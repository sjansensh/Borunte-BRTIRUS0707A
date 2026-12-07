"""Marker target: make one to print, and find it in a picture. Needs OpenCV (cv2).

The target is a grid of ArUco markers (black squares with a coded pattern). Each
marker is identified on its own, so the target still works when part of it is hidden
by the torch or blown out by glare, which a plain chessboard does not survive.

    board = MarkerBoard()                 # 5 x 4 markers, 30 mm, 8 mm gaps: fits on letter paper
    board.save_png("target.png")          # print at 100 % scale, glue to something FLAT and stiff
    pose = board.locate(image, K, dist)   # camera_T_target, 4x4, mm

After printing, MEASURE a marker with calipers and put the real size in
`marker_mm`: office printers are routinely 1 to 2 % off, and that error goes straight
into every distance the camera reports.

Camera intrinsics (K, dist) come from `calibrate_intrinsics` using 15 or more
pictures of the same target at different tilts and distances.
"""
from dataclasses import dataclass

import numpy as np

from .transforms import make


def _cv2():
    try:
        import cv2
    except ImportError as e:                        # pragma: no cover
        raise ImportError("camera functions need OpenCV: pip install opencv-contrib-python") from e
    if not hasattr(cv2, "aruco"):                   # pragma: no cover
        raise ImportError("this OpenCV build has no ArUco module; install opencv-contrib-python")
    return cv2


@dataclass
class MarkerBoard:
    cols: int = 5
    rows: int = 4
    marker_mm: float = 30.0
    gap_mm: float = 8.0
    dictionary: str = "DICT_5X5_100"

    def _dict(self):
        cv2 = _cv2()
        return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary))

    def _board(self):
        cv2 = _cv2()
        return cv2.aruco.GridBoard((self.cols, self.rows), self.marker_mm, self.gap_mm, self._dict())

    @property
    def size_mm(self):
        return (self.cols * self.marker_mm + (self.cols - 1) * self.gap_mm,
                self.rows * self.marker_mm + (self.rows - 1) * self.gap_mm)

    def image(self, px_per_mm=10.0, margin_mm=10.0):
        """Greyscale picture of the target. Returns (image, margin in pixels)."""
        w, h = self.size_mm
        margin = int(round(margin_mm * px_per_mm))
        size = (int(round(w * px_per_mm)) + 2 * margin, int(round(h * px_per_mm)) + 2 * margin)
        return self._board().generateImage(size, marginSize=margin, borderBits=1), margin

    def save_png(self, path, px_per_mm=10.0):
        _cv2().imwrite(str(path), self.image(px_per_mm)[0])

    def detect(self, image):
        """Marker corners and ids found in a picture: (corners, ids) or ([], None)."""
        cv2 = _cv2()
        det = cv2.aruco.ArucoDetector(self._dict(), cv2.aruco.DetectorParameters())
        corners, ids, _ = det.detectMarkers(image)
        return corners, ids

    def locate(self, image, K, dist=None, min_markers=4):
        """camera_T_target (4x4, mm) or None if too few markers were seen. Target frame:
        origin at the board's reference corner as OpenCV defines it, Z out of the print."""
        cv2 = _cv2()
        corners, ids = self.detect(image)
        if ids is None or len(ids) < min_markers:
            return None
        obj, img = self._board().matchImagePoints(corners, ids)
        if obj is None or len(obj) < 4 * min_markers:
            return None
        ok, rvec, tvec = cv2.solvePnP(obj, img, np.asarray(K, float),
                                      np.zeros(5) if dist is None else np.asarray(dist, float))
        if not ok:
            return None
        R, _ = cv2.Rodrigues(rvec)
        return make(R, tvec.ravel())

    def calibrate_intrinsics(self, images):
        """Camera matrix and distortion from 15+ pictures of the target. Returns (K, dist, rms_px)."""
        cv2 = _cv2()
        objs, imgs, size = [], [], None
        for im in images:
            size = im.shape[1], im.shape[0]
            corners, ids = self.detect(im)
            if ids is None or len(ids) < 6:
                continue
            o, i = self._board().matchImagePoints(corners, ids)
            objs.append(o.astype(np.float32))
            imgs.append(i.astype(np.float32))
        if len(objs) < 8:
            raise ValueError(f"only {len(objs)} usable pictures; take at least 15 at different tilts")
        rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None)
        return K, dist.ravel(), float(rms)


def pixel_to_plane(pixel, K, camera_T_plane):
    """Where the viewing ray through a pixel meets a known plane (the plane's Z = 0),
    in plane coordinates (mm). This is how a single camera measures on a flat table:
    it cannot measure depth, but on a KNOWN surface it does not need to."""
    K = np.asarray(K, float)
    ray = np.linalg.inv(K) @ np.array([pixel[0], pixel[1], 1.0])
    R, t = camera_T_plane[:3, :3], camera_T_plane[:3, 3]
    n = R[:, 2]                                   # plane normal in camera coordinates
    s = float(np.dot(n, t) / np.dot(n, ray))
    return R.T @ (s * ray - t)
