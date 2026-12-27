"""Crack detection. Edge steps come from 'structure forest updated(2).py'; Canny comes from AUV-System."""
import cv2
import numpy as np


def enhance(bgr):
    """CLAHE contrast and gamma correction, as in the original."""
    l, a, b = cv2.split(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB))
    l = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(l)
    out = cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)
    if out.mean() < 80:
        out = cv2.LUT(out, (((np.arange(256) / 255) ** (1 / 1.5)) * 255).astype(np.uint8))
    return out


class CrackDetector:
    def __init__(self, model_path=None):
        self.forest = None
        if model_path and hasattr(cv2, 'ximgproc'):
            self.forest = cv2.ximgproc.createStructuredEdgeDetection(str(model_path))

    def edges(self, bgr, scale):
        small = cv2.GaussianBlur(enhance(cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)), (3, 3), 0)
        if self.forest is not None:
            e = self.forest.detectEdges(cv2.cvtColor(small, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0)
            binary = (e > np.clip(e.mean() * 1.2, 0.1, 0.3)).astype(np.uint8) * 255
        else:
            binary = cv2.Canny(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), 50, 150)
        return cv2.morphologyEx(binary, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    def detect(self, bgr, distance, focal_px, bins=15):
        """Returns None, or a dict with the crack centre, path in pixels, and width and length in metres."""
        scale = 1.0 if distance > 0.8 else 0.5
        binary = self.edges(bgr, scale)
        gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        best, best_len = None, 0.0
        for c in cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            x, y, w, h = (int(a / scale) for a in cv2.boundingRect(c))
            if max(w, h) < 15:
                continue
            m = 6
            x0, y0 = max(0, x - m), max(0, y - m)
            roi = gray[y0:y + h + m, x0:x + w + m]
            wall = np.median(roi)
            found = self.dark_line(roi, wall, bins)
            if found is None:
                continue
            path, length, area = found
            if length > best_len:
                best_len = length
                path = path + [x0, y0]
                best = {'path': path, 'center': path.mean(0), 'length': length * distance / focal_px,
                        'width': area / length * distance / focal_px, 'distance': distance}
        if best is not None and not 0.03 < best['length'] < 1.0:
            return None
        return best

    @staticmethod
    def dark_line(roi, wall, bins):
        """Traces the largest dark, thin region: centre line, length and area in pixels."""
        dark = (roi < 0.62 * wall).astype(np.uint8)          # halfway between wall and crack brightness
        n, labels, stats, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        if n < 2:
            return None
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        ys, xs = np.nonzero(labels == k)
        if len(xs) < 20:
            return None
        pts = np.stack([xs, ys], 1).astype(float)
        mid = pts.mean(0)
        axis = np.linalg.svd(pts - mid, full_matrices=False)[2][0]
        if axis[0] < 0:
            axis = -axis
        t = (pts - mid) @ axis
        edges = np.linspace(t.min(), t.max() + 1e-6, bins + 1)
        path = np.array([pts[(t >= a) & (t < b)].mean(0) for a, b in zip(edges[:-1], edges[1:]) if ((t >= a) & (t < b)).any()])
        length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum() * bins / max(1, bins - 1)
        if len(path) < 3 or length < 4 * len(xs) / length:   # a crack is much longer than it is wide
            return None
        return path, length, float(len(xs))
