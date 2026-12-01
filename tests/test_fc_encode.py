import struct

from on_drone.fc_interface.base import StickCommand
from on_drone.fc_interface.encode import (
    encode_crsf_rc_channels,
    encode_msp_set_raw_rc,
    mavlink_rc_override_channels,
    stick_to_pwm,
)


def _crc8_dvb_s2(data: bytes) -> int:
    """Local CRC8-DVB-S2 (poly 0xD5) so the test does not trust the encoder."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _unpack_crsf_channel(payload: bytes, index: int) -> int:
    """Read one 11-bit CRSF channel from a 22-byte little-endian bitfield."""
    raw = int.from_bytes(payload, "little")
    return (raw >> (index * 11)) & 0x7FF


def test_neutral_sticks_are_center_and_low_throttle():
    roll, pitch, throttle, yaw = stick_to_pwm(StickCommand())
    assert (roll, pitch, yaw) == (1500, 1500, 1500)
    assert throttle == 1000


def test_full_right_roll_is_2000():
    roll, _pitch, _throttle, _yaw = stick_to_pwm(StickCommand(roll=1.0))
    assert roll == 2000


def test_msp_frame_header_and_checksum():
    frame = encode_msp_set_raw_rc(StickCommand(roll=1.0, pitch=-0.5, yaw=0.25, throttle=0.4))
    assert frame.startswith(b"$M<")
    size = frame[3]
    command = frame[4]
    payload = frame[5:-1]
    checksum = frame[-1]
    expected = size ^ command
    for byte in payload:
        expected ^= byte
    assert checksum == (expected & 0xFF)
    assert command == 200


def test_msp_payload_length_byte_is_16():
    frame = encode_msp_set_raw_rc(StickCommand())
    assert frame[3] == 16
    payload = frame[5:-1]
    assert len(payload) == 16
    channels = struct.unpack("<8H", payload)
    assert channels[:4] == stick_to_pwm(StickCommand())
    assert channels[4:] == (1500, 1500, 1500, 1500)


def test_crsf_frame_sync_length_and_crc():
    frame = encode_crsf_rc_channels(StickCommand(roll=0.2, throttle=0.5))
    assert frame[0] == 0xC8
    assert frame[1] == len(frame) - 2
    assert frame[2] == 0x16
    assert len(frame) - 2 == 24
    type_and_payload = frame[2:-1]
    assert frame[-1] == _crc8_dvb_s2(type_and_payload)


def test_crsf_full_right_roll_is_near_1811():
    frame = encode_crsf_rc_channels(StickCommand(roll=1.0))
    payload = frame[3:-1]
    assert len(payload) == 22
    assert abs(_unpack_crsf_channel(payload, 0) - 1811) <= 1
    assert _unpack_crsf_channel(payload, 4) == 992


def test_mavlink_override_sets_only_first_four_channels():
    cmd = StickCommand(roll=1.0, pitch=-1.0, yaw=0.25, throttle=0.5)
    channels = mavlink_rc_override_channels(cmd)
    assert channels[:4] == list(stick_to_pwm(cmd))
    assert channels[4:] == [0] * 14
    assert len(channels) == 18
