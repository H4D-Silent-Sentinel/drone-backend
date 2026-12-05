from on_drone.target_lock import TargetLock


def det(tid, status="pending", conf=0.8, box=(300, 200, 340, 240)):
    return {"id": tid, "conf": conf, "box": list(box), "verification": {"status": status}}


def test_never_locks_on_an_unconfirmed_box():
    lock = TargetLock()
    for status in ("pending", "unverified", "error", "rejected"):
        assert lock.update([det(1, status)], 0.0) is None
    assert lock.locked_id is None


def test_locks_on_confirmed_and_keeps_it_while_rereviewed():
    lock = TargetLock()
    assert lock.update([det(1, "confirmed"), det(2, "pending", conf=0.99)], 0.0)["id"] == 1
    # box grew as we closed in: verifier re-reviews (pending) -- the lock holds
    assert lock.update([det(1, "pending")], 0.1)["id"] == 1


def test_one_rejection_holds_and_asks_again_two_in_a_row_drop():
    asked = []
    lock = TargetLock()
    lock.recheck = asked.append
    lock.update([det(1, "confirmed")], 0.0)
    assert lock.update([det(1, "rejected")], 0.1)["id"] == 1  # one bad verdict: keep flying
    assert asked == [1]  # and look again right away
    assert lock.update([det(1, "pending")], 0.2)["id"] == 1  # re-review in flight
    assert lock.update([det(1, "rejected")], 0.3) is None and lock.locked_id is None  # second in a row


def test_confirmed_between_rejections_resets_the_count():
    lock = TargetLock()
    lock.update([det(1, "confirmed")], 0.0)
    lock.update([det(1, "rejected")], 0.1)
    lock.update([det(1, "confirmed")], 0.2)
    assert lock.update([det(1, "rejected")], 0.3)["id"] == 1


def test_rejection_does_not_count_while_a_cue_puts_a_drone_there():
    lock = TargetLock()
    lock.update([det(1, "confirmed")], 0.0)
    for i, status in enumerate(["rejected", "pending", "rejected", "pending", "rejected"]):
        assert lock.update([det(1, status)], 0.1 * (i + 1), cue_match=lambda t: True)["id"] == 1


def test_cue_confirms_a_drone_too_small_for_the_vlm():
    lock = TargetLock()
    tiny = lambda i: det(3, "unverified", conf=0.45, box=(600, 300, 606, 306))  # noqa: E731
    on_cue = lambda t: t["id"] == 3  # noqa: E731
    for i in range(3):
        assert lock.update([tiny(i)], i * 0.07, cue_match=on_cue) is None
    got = lock.update([tiny(3)], 0.21, cue_match=on_cue)
    assert got["id"] == 3 and lock.reason == "cue"
    assert TargetLock().update([tiny(0)] * 1, 0.0) is None  # without the cue: nothing


def test_a_vlm_rejected_track_is_not_locked_from_a_cue():
    lock = TargetLock()
    for i in range(6):
        assert lock.update([det(5, "rejected")], i * 0.07, cue_match=lambda t: True) is None


def test_brief_dropout_keeps_lock_and_picks_nothing_else():
    lock = TargetLock(lose_s=1.0)
    lock.update([det(1, "confirmed")], 0.0)
    assert lock.update([det(2, "confirmed")], 0.5) is None  # our drone is behind a building: coast, don't switch
    assert lock.update([det(1, "pending")], 0.8)["id"] == 1  # back
    assert lock.update([], 1.0) is None
    assert lock.update([det(2, "confirmed")], 2.5)["id"] == 2  # gone too long: a confirmed new one may lock


def test_without_vlm_needs_steady_confident_frames():
    lock = TargetLock(require_verified=False)
    for i in range(7):
        assert lock.update([det(1, "unverified", conf=0.8)], i * 0.03) is None
    assert lock.update([det(1, "unverified", conf=0.8)], 0.24)["id"] == 1
    gull = TargetLock(require_verified=False)
    confs = [0.35, 0.55, 0.7, 0.6, 0.72, 0.4, 0.66, 0.68, 0.7, 0.67, 0.5]  # spiky, like the close-seagull track
    assert all(gull.update([det(4, "unverified", conf=c)], i * 0.03) is None for i, c in enumerate(confs))


def test_new_id_where_the_drone_should_be_keeps_the_lock():
    from on_drone.target_lock import TargetLock
    t = [0.0]
    lock = TargetLock(clock=lambda: t[0])
    box = lambda x, tid, conf=0.8, st="confirmed": {"id": tid, "conf": conf, "label": "drone",  # noqa: E731
                                                    "box": [x, 300, x + 12, 312], "verification": {"status": st}}
    assert lock.update([box(600, 3)], t[0]) is not None and lock.locked_id == 3
    lock.predict = lambda: (612.0, 306.0, 50.0, 12.0)
    t[0] = 0.4
    got = lock.update([box(605, 9, st="pending")], t[0])  # YOLO renumbered it
    assert got is not None and lock.locked_id == 9 and lock.handovers == 1


def test_handover_ignores_a_box_far_from_the_prediction_or_the_wrong_size():
    from on_drone.target_lock import TargetLock
    t = [0.0]
    lock = TargetLock(clock=lambda: t[0])
    lock.update([{"id": 3, "conf": 0.8, "box": [600, 300, 612, 312], "verification": {"status": "confirmed"}}], 0.0)
    lock.predict = lambda: (606.0, 306.0, 50.0, 12.0)
    t[0] = 0.4
    far = {"id": 9, "conf": 0.8, "box": [900, 300, 912, 312], "verification": {"status": "pending"}}
    big = {"id": 10, "conf": 0.8, "box": [590, 290, 650, 350], "verification": {"status": "pending"}}
    assert lock.update([far, big], t[0]) is None and lock.locked_id == 3
