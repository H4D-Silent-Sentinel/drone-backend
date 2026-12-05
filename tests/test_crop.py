from on_drone.crop import crop_window, pick_in_crop


def test_window_stays_inside_the_frame():
    assert crop_window(640, 360, 1280, 720) == (320, 40, 960, 680)
    assert crop_window(10, 10, 1280, 720) == (0, 0, 640, 640)
    assert crop_window(1275, 715, 1280, 720) == (640, 80, 1280, 720)


def test_picks_the_predicted_drone_in_full_frame_pixels():
    dets = [{"box": [300, 300, 306, 306], "conf": 0.5, "label": "drone"},   # -> (620, 340)
            {"box": [10, 10, 16, 16], "conf": 0.9, "label": "drone"},       # far from the prediction
            {"box": [302, 302, 308, 308], "conf": 0.9, "label": "bird"}]
    got = pick_in_crop(dets, 320, 40, (624.0, 344.0, 30.0, 6.0))
    assert got["box"] == [620, 340, 626, 346] and got["conf"] == 0.5
    assert pick_in_crop(dets, 320, 40, (900.0, 600.0, 30.0, 6.0)) is None
