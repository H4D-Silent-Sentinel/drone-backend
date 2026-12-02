"""Pure RC packet builders. No serial I/O.

Channel order for every encoder is AETR, the order MSP and most RC stacks
use: roll, pitch, throttle, yaw. PWM microseconds are centered at 1500 with
a 1000–2000 range.
"""

from __future__ import annotations

import struct

from on_drone.fc_interface.base import StickCommand

MSP_SET_RAW_RC = 200
_PWM_MIN = 1000
_PWM_MAX = 2000
_CRSF_SYNC = 0xC8
_CRSF_RC_CHANNELS_PACKED = 0x16
_CRSF_US_MIN = 172  # 1000 µs
_CRSF_US_MAX = 1811  # 2000 µs
_CRSF_CENTER = 992  # 1500 µs
_CRSF_CHANNEL_COUNT = 16
_MAVLINK_OVERRIDE_CHANNELS = 18


def _clamp_pwm(pwm: float) -> int:
    rounded = int(round(pwm))
    if rounded < _PWM_MIN:
        return _PWM_MIN
    if rounded > _PWM_MAX:
        return _PWM_MAX
    return rounded


def stick_to_pwm(cmd: StickCommand) -> tuple[int, int, int, int]:
    """Map a stick command to PWM microseconds.

    Returns ``(roll, pitch, throttle, yaw)`` — AETR order, the same order
    MSP_SET_RAW_RC and CRSF RC channels use (roll, pitch, throttle, yaw).

    Roll, pitch, and yaw use ``1500 + value * 500``. Throttle uses
    ``1000 + throttle * 1000``. Each channel is rounded to the nearest
    microsecond and clamped to 1000–2000.
    """

    def axis(value: float) -> int:
        return _clamp_pwm(1500.0 + float(value) * 500.0)

    roll = axis(cmd.roll)
    pitch = axis(cmd.pitch)
    throttle = _clamp_pwm(1000.0 + float(cmd.throttle) * 1000.0)
    yaw = axis(cmd.yaw)
    return (roll, pitch, throttle, yaw)


def encode_msp_set_raw_rc(cmd: StickCommand) -> bytes:
    """Build an MSP v1 ``MSP_SET_RAW_RC`` (command 200) frame.

    Frame layout is ``$M< | size | cmd | payload | checksum``. The payload
    is eight little-endian uint16 channels: roll, pitch, throttle, yaw,
    then 1500 µs for the four remaining aux slots (channels 5–8). The
    checksum is the XOR of the size byte, the command byte, and every
    payload byte.
    """
    roll, pitch, throttle, yaw = stick_to_pwm(cmd)
    channels = (roll, pitch, throttle, yaw, 1500, 1500, 1500, 1500)
    payload = struct.pack("<8H", *channels)
    size = len(payload)
    checksum = size ^ MSP_SET_RAW_RC
    for byte in payload:
        checksum ^= byte
    return b"$M<" + bytes((size, MSP_SET_RAW_RC)) + payload + bytes((checksum & 0xFF,))


def _pwm_to_crsf(pwm: int) -> int:
    """Linear map of 1000–2000 µs onto CRSF units 172–1811.

    1000 µs → 172, 1500 µs → 992, 2000 µs → 1811.
    """
    if pwm < _PWM_MIN:
        pwm = _PWM_MIN
    elif pwm > _PWM_MAX:
        pwm = _PWM_MAX
    span = _CRSF_US_MAX - _CRSF_US_MIN
    return _CRSF_US_MIN + ((pwm - _PWM_MIN) * span + 500) // 1000


def _pack_crsf_channels(channels: tuple[int, ...]) -> bytes:
    """Pack 16 11-bit channels into 22 bytes, least-significant bit first."""
    packed = 0
    for index, value in enumerate(channels):
        packed |= (value & 0x7FF) << (index * 11)
    return packed.to_bytes(22, "little")


def _crc8_dvb_s2(data: bytes) -> int:
    """CRC8-DVB-S2 (poly 0xD5, init 0) over ``data``."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def encode_crsf_rc_channels(cmd: StickCommand) -> bytes:
    """Build a CRSF RC channels packed frame (type 0x16).

    Frame layout is ``sync (0xC8) | length | type | payload | crc8``.
    ``length`` counts every byte after itself (type + payload + crc).
    The payload is 16 channels of 11 bits, packed little-endian into 22
    bytes. Channel order is roll, pitch, throttle, yaw, then center
    (992) for the unused channels. Stick channels are converted from PWM
    with 172 = 1000 µs, 992 = 1500 µs, and 1811 = 2000 µs. The CRC is
    CRC8-DVB-S2 over type and payload.
    """
    roll, pitch, throttle, yaw = stick_to_pwm(cmd)
    sticks = (
        _pwm_to_crsf(roll),
        _pwm_to_crsf(pitch),
        _pwm_to_crsf(throttle),
        _pwm_to_crsf(yaw),
    )
    channels = sticks + (_CRSF_CENTER,) * (_CRSF_CHANNEL_COUNT - len(sticks))
    payload = _pack_crsf_channels(channels)
    typed = bytes((_CRSF_RC_CHANNELS_PACKED,)) + payload
    crc = _crc8_dvb_s2(typed)
    length = len(typed) + 1  # type + payload + crc
    return bytes((_CRSF_SYNC, length)) + typed + bytes((crc,))


def mavlink_rc_override_channels(cmd: StickCommand) -> list[int]:
    """Channel array for a MAVLink v2 RC_CHANNELS_OVERRIDE (message id 70).

    Returns 18 PWM microsecond values. The first four are roll, pitch,
    throttle, yaw (same AETR order as :func:`stick_to_pwm`). Every other
    channel is 0.

    0 means "do not override this channel": the flight controller should
    leave that channel alone. Only the four stick channels are filled in.
    This does not build a MAVLink frame and does not depend on pymavlink.
    """
    roll, pitch, throttle, yaw = stick_to_pwm(cmd)
    channels = [0] * _MAVLINK_OVERRIDE_CHANNELS
    channels[0] = roll
    channels[1] = pitch
    channels[2] = throttle
    channels[3] = yaw
    return channels
