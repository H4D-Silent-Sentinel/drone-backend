import json
import re

from on_drone.sim.closed_loop import SCENARIOS, run, write_view


def test_replay_page_embeds_frames(tmp_path):
    frames = []
    m = run(SCENARIOS[3], seconds=8.0, seed=1, record=frames)
    assert len(frames) == 80  # 10 per second
    f = frames[-1]
    assert len(f["chaser"]) == 6 and len(f["target"]) == 3
    out = tmp_path / "replay.html"
    write_view(str(out), SCENARIOS[3], frames, m)
    html = out.read_text()
    assert "__DATA__" not in html
    data = json.loads(re.search(r"const DATA = (\{.*?\});\n", html).group(1))
    assert data["frames"][0]["t"] == 0.0 and len(data["world"]["buildings"]) == 25
