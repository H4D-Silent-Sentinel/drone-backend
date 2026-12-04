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


def test_rejected_drops_the_lock():
    lock = TargetLock()
    lock.update([det(1, "confirmed")], 0.0)
    assert lock.update([det(1, "rejected")], 0.1) is None and lock.locked_id is None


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
