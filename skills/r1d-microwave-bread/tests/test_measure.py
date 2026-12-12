"""Tests of perception/measure.py on synthetic images: the camera model and what is refused."""
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from perception import measure
from robot.config import params
from steps import scene as known
from steps.runtime import Fail

MW_TUNED = params(measure.MICROWAVE)
PLATE_TUNED = params(measure.PLATE)
KNOWN = known.load("microwave_worktop")


def frame(K=None, dist=None, T=None, rgb=None):
    K = np.array([[122.0, 0, 271.5], [0, 122.0, 223.5], [0, 0, 1]]) if K is None else K
    if T is None:   # a camera 1.4 m up at the origin, looking along +x and 30 degrees down
        a = math.radians(30.0)
        R = np.array([[0, -math.sin(a), math.cos(a)], [-1, 0, 0], [0, -math.cos(a), -math.sin(a)]])
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, [0, 0, 1.4]
    rgb = np.full((448, 544, 3), 128, np.uint8) if rgb is None else rgb
    return SimpleNamespace(K=K, T_world_cam=T, dist=dist, rgb=rgb, camera="head", frame_id="f1")


@pytest.mark.parametrize("dist", [None, {"model": "fisheye", "coeffs": [0.0, 0.0, 0.0, 0.0]},
                                  {"model": "fisheye", "coeffs": [-0.02, 0.003, 0.0, 0.0]}])
def test_a_world_point_put_on_the_worktop_through_its_pixel_comes_back(dist):
    view = measure.View(frame(dist=dist))
    points = np.array([[0.9, 0.2, KNOWN.worktop_z], [1.2, -0.3, KNOWN.worktop_z], [0.7, 0.0, KNOWN.worktop_z]])
    uv, seen = view.pixels(points)
    assert seen.all()
    for (u, v), p in zip(uv, points, strict=True):
        back = view.on_plane(u, v, KNOWN.worktop_z)
        assert back is not None and np.allclose(back, p, atol=1e-3)


def test_a_camera_without_calibration_measures_nothing():
    with pytest.raises(Fail) as e:
        measure.View(SimpleNamespace(K=None, T_world_cam=None, rgb=np.zeros((4, 4, 3)), camera="head"))
    assert e.value.reason == "no_calibration"


def test_pixels_with_names_the_microwave_does_not_have_are_refused():
    with pytest.raises(Fail) as e:
        measure.fit_microwave(frame(), MW_TUNED, pixels={"top_left_corner": [100, 100]})
    assert e.value.reason == "bad_pixels" and "front_top_left" in e.value.why


def test_a_plate_with_nothing_to_say_where_it_is_is_not_looked_for_everywhere():
    with pytest.raises(Fail) as e:
        measure.fit_plate(frame(), PLATE_TUNED)
    assert e.value.reason == "not_found"


def test_inside_the_microwave_the_likeliest_place_is_taken_where_the_plate_is_not_measured():
    """likeliest_plate gives the cavity's middle on a blank image, and a faint plate's place within its err_m."""
    mw = KNOWN.microwave
    at = (0.7, 0.0, 0.0)
    middle = np.array([(mw.opening_x + mw.back_x) / 2, mw.opening_mid])
    fit = measure.likeliest_plate(frame(), PLATE_TUNED, at, mw.floor_z, why="none")
    assert np.linalg.norm(known.to_object(at, fit.p)[:2] - middle) <= 0.005
    assert fit.rough == "none" and fit.err_m == PLATE_TUNED["rough_err_m"] and fit.brief()["rough"] == "none"
    # a plate 8 cm off the middle, darker than the floor by less than edge_contrast: within the error given
    plate = np.array([0.13, 0.08])
    f = frame()
    z = mw.floor_z + KNOWN.plate_rim_z - KNOWN.worktop_z
    rim = np.array([known.to_world(at, [plate[0] + KNOWN.plate_radius * math.cos(a), plate[1] + KNOWN.plate_radius * math.sin(a), z])
                    for a in np.linspace(0, 2 * math.pi, 72, endpoint=False)])
    cv2.fillPoly(f.rgb, [np.round(measure.View(f).pixels(rim)[0]).astype(np.int32)], (112, 112, 112))
    with pytest.raises(Fail) as e:
        measure.fit_plate(f, PLATE_TUNED, support_z=mw.floor_z, microwave_at=at)
    fit = measure.likeliest_plate(f, PLATE_TUNED, at, mw.floor_z, why=e.value.why)
    assert np.linalg.norm(known.to_object(at, fit.p)[:2] - plate) <= fit.err_m


def test_a_microwave_out_of_the_image_gives_no_likeliest_place():
    with pytest.raises(Fail) as e:
        measure.likeliest_plate(frame(), PLATE_TUNED, (-1.0, 0.0, 0.0), KNOWN.microwave.floor_z)
    assert e.value.reason == "not_found"


def test_an_even_image_has_no_microwave_in_it():
    with pytest.raises(Fail) as e:
        measure.fit_microwave(frame(), MW_TUNED, near=[1.2, 0.0, 0.0])
    assert e.value.reason in ("not_found", "bad_fit")


def test_an_even_image_has_no_microwave_in_it_when_looked_for_everywhere():
    """With neither pixels nor an earlier pose, the whole image is searched and no microwave is found."""
    with pytest.raises(Fail) as e:
        measure.fit_microwave(frame(), MW_TUNED)
    assert e.value.reason in ("not_found", "bad_fit")

