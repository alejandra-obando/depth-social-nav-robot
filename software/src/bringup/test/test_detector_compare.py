import cv2
import numpy as np

from bringup.detector_compare import Comparer, overall, parse_station, summarise, truth
from perception.camera import Intrinsics

K = Intrinsics.from_fov(640, 480, 42.0)


def scene(z, x=0.0, tag=True, size=0.21):
    """White wall with a tag36h11 (ID 0, white margin) of side ``size`` at depth z, x to the right."""
    img = np.full((480, 640), 200, np.uint8)
    side = K.fx * size / z
    cx, cy = K.cx + K.fx * x / z, K.cy
    if tag:
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        t = cv2.aruco.generateImageMarker(d, 0, 8 * 40)
        t = cv2.copyMakeBorder(t, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        full = int(round(side * 10 / 8))
        t = cv2.resize(t, (full, full), interpolation=cv2.INTER_AREA)
        x0, y0 = int(round(cx - full / 2)), int(round(cy - full / 2))
        img[y0:y0 + full, x0:x0 + full] = t
    else:                                            # a dark square that is not a tag (a black box)
        s = int(round(side))
        x0, y0 = int(round(cx - s / 2)), int(round(cy - s / 2))
        img[y0:y0 + s, x0:x0 + s] = 20
    return img


def test_parse_station():
    assert parse_station("1.5") == (1.5, 0.0, "")
    assert parse_station("2,0 -0,4 tilted 45") == (2.0, -0.4, "tilted 45")
    assert parse_station("nothing black bag") == (None, None, "black bag")
    assert parse_station("nada") == (None, None, "")
    assert parse_station("hello") is None


def test_truth():
    d, deg = truth(1.0, 1.0)
    assert np.isclose(d, 2 ** 0.5) and np.isclose(deg, 45.0)


def test_both_find_the_tag_and_its_distance():
    comp = Comparer(K, decimate=1.0)
    for z, x in ((1.0, 0.0), (2.0, 0.3)):
        a, b = comp.run(scene(z, x))
        td, tdeg = truth(z, -x)                      # x to the right = negative left offset
        assert a["detected"] and a["tag_id"] == 0
        assert abs(a["dist"] - td) < 0.05 * td and abs(a["deg"] - tdeg) < 1.5
        assert b["detected"]
        assert abs(b["dist"] - td) < 0.05 * td and abs(b["deg"] - tdeg) < 1.5


def test_centroid_takes_any_dark_square_apriltag_does_not():
    a, b = Comparer(K, decimate=1.0).run(scene(1.5, tag=False))
    assert not a["detected"]
    assert b["detected"]


def test_summary_and_overall():
    comp = Comparer(K, decimate=1.0)
    rows = []
    for st, (img, x) in enumerate(((scene(1.0), 1.0), (scene(1.5, tag=False), None)), start=1):
        td, tdeg = truth(x, 0.0) if x else (None, None)
        for k in range(3):
            for r in comp.run(img):
                rows.append(dict(station=st, note="", true_dist=td, true_deg=tdeg, method=r["method"],
                                 detected=r["detected"], tag_id=r.get("tag_id"), candidates=r["candidates"],
                                 dist=r.get("dist"), deg=r.get("deg"), ms=r["ms"]))
    s = summarise(rows)
    by = {(x["station"], x["method"]): x for x in s}
    assert by[(1, "apriltag")]["detected_pct"] == 100 and by[(1, "apriltag")]["dist_err_pct"] < 5
    assert by[(2, "apriltag")]["detected_pct"] == 0
    assert by[(2, "centroid")]["detected_pct"] == 100            # false detection
    text = overall(s)
    assert "apriltag" in text and "centroid" in text
