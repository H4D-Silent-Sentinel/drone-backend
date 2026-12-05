"""Our copy of Tai's Range city generator must build exactly his buildings.

tests/data_tai_cities.json was produced by running the generator extracted from his page
(trzaidi.github.io) under node."""
import json
from pathlib import Path

import pytest

from on_drone.sim.cities import CITIES, blocks, buildings, street

REF = json.loads((Path(__file__).parent / "data_tai_cities.json").read_text())


@pytest.mark.parametrize("city", sorted(CITIES))
def test_same_buildings_as_his_page(city):
    mine = [[b["x"], b["z"], b["w"], b["d"], b["h"]] for b in blocks(city) if not b.get("hq")]
    ref = REF[city]
    assert len(mine) == ref["count"]
    assert mine[:3] == ref["first"] and mine[-1] == ref["last"]


def test_streets_are_clear():
    for city in CITIES:
        for i in (-3.5, 0.5, 2.5):
            for j in (-2.5, -0.5, 1.5):
                e, n = street(city, i, j)
                assert not any(b.contains((e, n, 1.0)) for b in buildings(city)), (city, i, j)
