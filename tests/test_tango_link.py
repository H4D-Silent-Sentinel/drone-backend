import json
import socket
import time

from on_drone.telemetry.tango_link import TangoLink


def _send(port: int, msg: dict) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(json.dumps(msg).encode(), ("127.0.0.1", port))
    sock.close()
    time.sleep(0.05)  # give the receiver's OS buffer a moment


def _sticks_msg(**over) -> dict:
    m = {
        "v": 1, "type": "sticks", "src": "tango", "t": time.time(), "connected": True,
        "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.5,
        "autonomous": True, "override": False, "deflection": 0.0,
    }
    m.update(over)
    return m


def test_valid_message_is_parsed():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(autonomous=True, deflection=0.07))
    link.poll()
    r = link.reading()
    assert r.connected and r.switch_autonomous and abs(r.stick_deflection - 0.07) < 1e-9
    link.close()


def test_wrong_type_is_ignored():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    _send(port, {"v": 1, "type": "controls", "src": "tango", "t": time.time(), "connected": True, "state": {}})
    link.poll()
    r = link.reading()
    # no `sticks` message was ever accepted, so the failsafe default applies
    assert not r.connected and not r.switch_autonomous and r.stick_deflection == 1.0
    link.close()


def test_malformed_datagram_does_not_crash():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(b"not json{{{", ("127.0.0.1", port))
    sock.close()
    time.sleep(0.05)
    link.poll()  # must not raise
    r = link.reading()
    assert not r.connected and r.stick_deflection == 1.0
    link.close()


def test_no_message_ever_received_fails_to_manual():
    link = TangoLink(port=0)
    r = link.reading()
    assert not r.connected
    assert not r.switch_autonomous
    assert r.stick_deflection == 1.0
    link.close()


def test_stale_reading_fails_to_manual_even_if_connected_was_true():
    link = TangoLink(port=0, stale_s=0.3)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(autonomous=True, connected=True, deflection=0.0))
    link.poll()
    fresh = link.reading()
    assert fresh.connected and fresh.switch_autonomous  # sanity: it was live right after receipt

    time.sleep(0.4)  # now older than stale_s=0.3
    stale = link.reading()
    assert not stale.connected
    assert not stale.switch_autonomous
    assert stale.stick_deflection == 1.0
    link.close()


def test_disconnected_flag_fails_to_manual_even_if_fresh():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(connected=False, autonomous=True, deflection=0.0))
    link.poll()
    r = link.reading()
    assert not r.connected
    assert not r.switch_autonomous
    assert r.stick_deflection == 1.0
    link.close()


def test_staleness_uses_receive_time_not_the_sender_clock():
    link = TangoLink(port=0, stale_s=0.3)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(t=time.time() - 3600))  # laptop clock an hour behind
    link.poll()
    assert link.reading().connected  # just arrived: fresh
    link.close()


def test_late_or_duplicate_seq_is_dropped():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(seq=10, autonomous=True))
    _send(port, _sticks_msg(seq=9, autonomous=False))  # arrived late
    _send(port, _sticks_msg(seq=10, autonomous=False))  # duplicate
    link.poll()
    assert link.reading().switch_autonomous is True and link.dropped == 2
    link.close()


def test_seq_restart_is_accepted_once_the_link_went_stale():
    t = [100.0]
    link = TangoLink(port=0, stale_s=0.5, clock=lambda: t[0])
    link._handle(json.dumps(_sticks_msg(seq=500)).encode())
    t[0] += 2.0  # tango fly restarted
    link._handle(json.dumps(_sticks_msg(seq=1, autonomous=False)).encode())
    assert link.reading().seq == 1
    link.close()


def test_throttle_and_standoff_are_passed_through():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    _send(port, _sticks_msg(throttle=0.42, standoff_m=22.5))
    link.poll()
    r = link.reading()
    assert r.throttle == 0.42 and r.standoff_m == 22.5
    link.close()


def test_status_goes_back_to_the_sender():
    link = TangoLink(port=0)
    port = link.sock.getsockname()[1]
    laptop = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    laptop.settimeout(1.0)
    laptop.sendto(json.dumps(_sticks_msg()).encode(), ("127.0.0.1", port))
    time.sleep(0.05)
    link.poll()
    link.send_status({"mode": "autonomous", "reason": "tracking", "range_m": 14.0})
    reply = json.loads(laptop.recvfrom(4096)[0])
    assert reply["type"] == "pursuer_status" and reply["range_m"] == 14.0
    laptop.close()
    link.close()
