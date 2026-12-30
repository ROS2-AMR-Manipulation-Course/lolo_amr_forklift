"""ArUco detection and marker pose, without ROS. Works with OpenCV 4.6 (installed) and the 4.7+ API.

Marker frame: X right, Y up, Z out of the marker face (towards the camera).
Pose is given in the camera optical frame (X right, Y down, Z forward).
"""
import cv2
import numpy as np

# Pallet face layout: pallet n carries marker n on the centre block, n + 30 on the left block and n + 60 on
# the right block (left/right as seen by the viewer). Pallets 0 to 29 (DICT_4X4_100 has 100 ids; was 10 pallets
# with ID_STEP 10 until 2026-12-17, so ids of the same pallet number changed). One small marker gives a good position but a poor
# angle; the three together span 0.7 m and give the angle.
ID_STEP = 30
SIDE_OFFSET = 0.385                                  # m, outer block centres of the 0.88 m wide marker pallets
SLOT_X = {0: 0.0, 1: -SIDE_OFFSET, 2: SIDE_OFFSET}   # slot -> position along the marker X axis
MAX_REPROJECTION_PX = 2.0                            # reject a combined pose that does not fit one flat face


class MarkerDetector:

    def __init__(self, dictionary_name='DICT_4X4_100', marker_size=0.06):
        if not hasattr(cv2.aruco, dictionary_name):
            raise ValueError(f'unknown ArUco dictionary: {dictionary_name}')
        self.size = float(marker_size)
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        new_api = hasattr(cv2.aruco, 'ArucoDetector')
        params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
        # The pallet marker is small in the image: accept smaller outlines and refine the corners.
        # Window 2, not the default 5: with 4 to 8 px per cell a 5 px window snaps to inner cell corners
        # (offline render: 134 mm error at 1.5 m with 5, 6 mm with 2).
        params.minMarkerPerimeterRate = 0.01
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 2
        self.params = params
        self._detector = cv2.aruco.ArucoDetector(self.dictionary, params) if new_api else None
        h = self.size / 2.0
        # Same order as OpenCV corners: top-left, top-right, bottom-right, bottom-left.
        self.object_points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)

    def detect(self, gray, camera_matrix, distortion):
        """Return a list of (marker_id, translation, quaternion_xyzw, corners)."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        if ids is None:
            return []
        found = []
        for marker_id, c in zip(ids.flatten(), corners):
            # Only pallet IDs exist here. The white plate around a marker is sometimes read as another ID.
            if marker_id >= ID_STEP * len(SLOT_X):
                continue
            ok, rvec, tvec = cv2.solvePnP(self.object_points, c.reshape(4, 2).astype(np.float64),
                                          camera_matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                rotation, _ = cv2.Rodrigues(rvec)
                found.append((int(marker_id), tvec.reshape(3), quaternion_from_matrix(rotation), c))
        return found

    def pallet_poses(self, found, camera_matrix, distortion):
        """One pose per pallet from all its visible markers: {pallet: (translation, quaternion, count)}.

        The pose is that of the centre marker position, also when only side markers are visible.
        A pallet with a single visible marker is included with count 1 (its angle is unreliable).
        """
        groups = {}
        for marker_id, t, q, corners in found:
            slot, pallet = divmod(marker_id, ID_STEP)
            if slot in SLOT_X:
                groups.setdefault(pallet, []).append((slot, t, q, corners))
        poses = {}
        for pallet, markers in groups.items():
            if len(markers) == 1:
                slot, t, q, _ = markers[0]
                if slot == 0:
                    poses[pallet] = (t, q, 1)
                continue
            points = np.vstack([self.object_points + [SLOT_X[m[0]], 0, 0] for m in markers])
            pixels = np.vstack([m[3].reshape(4, 2) for m in markers]).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(points, pixels, camera_matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
            if ok:
                projected, _ = cv2.projectPoints(points, rvec, tvec, camera_matrix, distortion)
                error = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - pixels) ** 2, axis=1)))
                if error <= MAX_REPROJECTION_PX:
                    rotation, _ = cv2.Rodrigues(rvec)
                    poses[pallet] = (tvec.reshape(3), quaternion_from_matrix(rotation), len(markers))
        return poses


def quaternion_from_matrix(m):
    """Quaternion (x, y, z, w) of a 3x3 rotation matrix."""
    k = np.array([
        [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
        [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
        [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
        [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], m[0, 0] + m[1, 1] + m[2, 2]]]) / 3.0
    values, vectors = np.linalg.eigh(k)
    q = vectors[:, np.argmax(values)]
    return q if q[3] >= 0 else -q


def marker_cells(dictionary_name, marker_id):
    """Grid of booleans (True = black), including the one-cell black border."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    n = dictionary.markerSize + 2
    if hasattr(cv2.aruco, 'generateImageMarker'):
        image = cv2.aruco.generateImageMarker(dictionary, marker_id, n)
    else:
        image = cv2.aruco.drawMarker(dictionary, marker_id, n)
    return image < 128
