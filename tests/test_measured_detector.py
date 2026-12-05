import json
import random

from on_drone.sim.city import YoloSim, measured_curve


def _curve(tmp_path, rows):
    p = tmp_path / "c.json"
    p.write_text(json.dumps({"rows": rows}))
    return measured_curve(p)


def test_curve_bins_and_persistent_misses(tmp_path):
    # 10 px drone: found, found, missed, missed, missed, found ...; a 40 px one always found
    hits = [1, 1, 0, 0, 0, 1, 1, 0, 0, 0]
    rows = [{"id": i, "span": 10.0, "conf": 0.7 if h else 0.0, "hit": bool(h), "fp": 0} for i, h in enumerate(hits)]
    rows += [{"id": 100 + i, "span": 40.0, "conf": 0.9, "hit": True, "fp": 0} for i in range(5)]
    c = _curve(tmp_path, rows)
    b = next(b for b in c["bins"] if b["lo"] == 8)
    assert b["p"] == 0.4 and b["p_after_hit"] == 0.5 and b["p_after_miss"] == 0.2 and b["confs"] == [0.7] * 4
    assert next(b for b in c["bins"] if b["lo"] == 32)["p"] == 1.0


def test_yolosim_uses_model_input_size(tmp_path):
    # found only from 16 model px: a 20 px box is 10 px at imgsz 640 (missed), 20 px at 1280 or in a crop
    rows = [{"id": i, "span": s, "conf": 0.8, "hit": s >= 16, "fp": 0} for i, s in enumerate([10.0, 20.0] * 20)]
    c = _curve(tmp_path, rows)
    box = ([0, 0, 20, 20], 20.0, None)
    small = YoloSim(random.Random(1), curve=c, imgsz=640)
    big = YoloSim(random.Random(1), curve=c, imgsz=1280)
    assert not any(small.detect("target", box, t * 0.1, 0.85) for t in range(30))
    assert all(big.detect("target", box, t * 0.1, 0.85) for t in range(30))
    assert all(small.detect("target", box, t * 0.1, 0.85, crop=True) for t in range(30))
    # other objects keep the idealised model
    assert YoloSim(random.Random(1), curve=c).detect("bird", box, 0.0, 0.45) is not None
