"""CAN 2.0A/2.0B frame model, candump codec, DBC bit-field packing, and CRC-15."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import re
from typing import Iterable, Tuple

MAX_STD_ID = 0x7FF
MAX_EXT_ID = 0x1FFFFFFF
MAX_CAN_DLC = 8
CAN_CRC15_POLY = 0x4599

_CANDUMP_RE = re.compile(
    r"^\s*(?:\((?P<ts>\d+(?:\.\d+)?)\)\s+)?(?P<iface>[A-Za-z0-9_.-]+)\s+"
    r"(?P<can_id>[0-9A-Fa-f]{3,8})#(?P<payload>(?:[0-9A-Fa-f]{2})*|R\d?)\s*$"
)


class ByteOrder(str, Enum):
    """DBC signal byte ordering (@1 little-endian / Intel, @0 big-endian / Motorola)."""

    LITTLE_ENDIAN = "little_endian"
    BIG_ENDIAN = "big_endian"


@dataclass(frozen=True)
class CanFrame:
    """Immutable representation of a classic CAN 2.0A (11-bit) or 2.0B (29-bit) frame."""

    arbitration_id: int
    data: bytes = b""
    is_extended_id: bool = False
    is_remote_frame: bool = False
    timestamp_s: float = 0.0
    remote_dlc: int = 0  # length a remote frame asks for; it carries no data

    def __post_init__(self) -> None:
        if not isinstance(self.data, (bytes, bytearray)):
            raise TypeError("data must be bytes or bytearray.")
        raw = bytes(self.data)
        object.__setattr__(self, "data", raw)

        if len(raw) > MAX_CAN_DLC:
            raise ValueError(f"CAN 2.0 payload length must be 0..8 bytes, got {len(raw)}.")
        if self.arbitration_id < 0:
            raise ValueError("arbitration_id must be non-negative.")

        limit = MAX_EXT_ID if self.is_extended_id else MAX_STD_ID
        if self.arbitration_id > limit:
            kind = "29-bit extended" if self.is_extended_id else "11-bit standard"
            raise ValueError(
                f"arbitration_id 0x{self.arbitration_id:X} exceeds {kind} limit 0x{limit:X}."
            )
        if not 0 <= self.remote_dlc <= MAX_CAN_DLC:
            raise ValueError("remote_dlc must be 0..8.")
        if self.is_remote_frame and raw:
            raise ValueError("A remote frame carries no data.")
        if not self.is_remote_frame and self.remote_dlc:
            raise ValueError("remote_dlc applies to remote frames only.")
        if self.timestamp_s < 0.0:
            raise ValueError("timestamp_s must be non-negative.")

    @property
    def dlc(self) -> int:
        """Data Length Code (0..8)."""
        return self.remote_dlc if self.is_remote_frame else len(self.data)

    def to_candump_line(self, channel: str = "can0") -> str:
        """Format frame as a Linux SocketCAN candump log line."""
        if not channel:
            raise ValueError("channel must be non-empty.")
        id_str = f"{self.arbitration_id:08X}" if self.is_extended_id else f"{self.arbitration_id:03X}"
        if self.is_remote_frame:
            payload_str = f"R{self.remote_dlc}" if self.remote_dlc else "R"
        else:
            payload_str = self.data.hex().upper()
        return f"({self.timestamp_s:.6f}) {channel} {id_str}#{payload_str}"

    @classmethod
    def from_candump_line(cls, line: str) -> Tuple[str, "CanFrame"]:
        """Parse a Linux SocketCAN candump line into (channel, CanFrame)."""
        match = _CANDUMP_RE.match(line)
        if not match:
            raise ValueError(f"Invalid candump line: {line!r}")

        ts = float(match.group("ts")) if match.group("ts") is not None else 0.0
        iface = match.group("iface")
        id_hex = match.group("can_id")
        payload_hex = match.group("payload")

        arb_id = int(id_hex, 16)
        is_ext = len(id_hex) > 3 or arb_id > MAX_STD_ID
        is_rtr = payload_hex.startswith("R")
        data = b"" if is_rtr else bytes.fromhex(payload_hex)
        return iface, cls(
            arbitration_id=arb_id,
            data=data,
            is_extended_id=is_ext,
            is_remote_frame=is_rtr,
            timestamp_s=ts,
            remote_dlc=int(payload_hex[1:] or 0) if is_rtr else 0,
        )


def _signal_bit_positions(
    start_bit: int, length: int, byte_order: ByteOrder, num_bytes: int
) -> Tuple[int, ...]:
    """Return ordered bit positions (MSB-first) in a byte array of size num_bytes.

    Intel (little-endian): start_bit is LSB; bits advance start_bit + 0 .. start_bit + length - 1.
    Motorola (big-endian, Vector DBC @0): start_bit is MSB; steps down within byte and wraps
    bit -1 -> bit 7 of byte + 1.
    """
    if length <= 0 or length > 64:
        raise ValueError("Signal bit length must be in 1..64.")
    if start_bit < 0 or start_bit >= num_bytes * 8:
        raise ValueError(f"start_bit {start_bit} out of range for {num_bytes}-byte payload.")

    if byte_order == ByteOrder.LITTLE_ENDIAN:
        max_bit = start_bit + length - 1
        if max_bit >= num_bytes * 8:
            raise ValueError("Little-endian signal extends past payload end.")
        # Return MSB-first order so callers can accumulate uniformly
        return tuple(start_bit + k for k in range(length - 1, -1, -1))

    # Motorola big-endian sawtooth traversal from MSB (start_bit) toward LSB
    positions = []
    byte_idx = start_bit // 8
    bit_in_byte = start_bit % 8
    for _ in range(length):
        if byte_idx >= num_bytes:
            raise ValueError("Big-endian signal extends past payload end.")
        positions.append(byte_idx * 8 + bit_in_byte)
        bit_in_byte -= 1
        if bit_in_byte < 0:
            bit_in_byte = 7
            byte_idx += 1
    return tuple(positions)


def extract_raw_bits(
    payload: bytes,
    start_bit: int,
    length: int,
    byte_order: ByteOrder = ByteOrder.LITTLE_ENDIAN,
    is_signed: bool = False,
) -> int:
    """Extract an unsigned or two's-complement signed integer from a CAN payload."""
    positions = _signal_bit_positions(start_bit, length, byte_order, len(payload))
    raw = 0
    for pos in positions:
        bit_val = (payload[pos // 8] >> (pos % 8)) & 1
        raw = (raw << 1) | bit_val

    if is_signed and (raw & (1 << (length - 1))):
        raw -= 1 << length
    return raw


def insert_raw_bits(
    payload: bytearray,
    raw_value: int,
    start_bit: int,
    length: int,
    byte_order: ByteOrder = ByteOrder.LITTLE_ENDIAN,
    is_signed: bool = False,
) -> None:
    """Pack an integer raw_value into mutable CAN payload bytes in-place."""
    if is_signed:
        min_v = -(1 << (length - 1))
        max_v = (1 << (length - 1)) - 1
    else:
        min_v = 0
        max_v = (1 << length) - 1
    if raw_value < min_v or raw_value > max_v:
        raise ValueError(
            f"raw_value {raw_value} out of range [{min_v}, {max_v}] for {length}-bit signal."
        )

    positions = _signal_bit_positions(start_bit, length, byte_order, len(payload))
    unsigned_val = raw_value & ((1 << length) - 1)
    for idx, pos in enumerate(positions):
        shift = length - 1 - idx
        bit_val = (unsigned_val >> shift) & 1
        byte_i = pos // 8
        mask = 1 << (pos % 8)
        if bit_val:
            payload[byte_i] |= mask
        else:
            payload[byte_i] &= ~mask & 0xFF


def encode_physical(value: float, scale: float, offset: float, is_signed: bool, length: int) -> int:
    """Convert engineering physical value to quantized integer raw signal value."""
    if scale == 0.0:
        raise ValueError("scale must be non-zero.")
    raw = int(round((value - offset) / scale))
    min_v = -(1 << (length - 1)) if is_signed else 0
    max_v = (1 << (length - 1)) - 1 if is_signed else (1 << length) - 1
    if raw < min_v or raw > max_v:
        raise ValueError(f"Physical value {value} maps to raw {raw} outside [{min_v}, {max_v}].")
    return raw


def decode_physical(raw_value: int, scale: float, offset: float) -> float:
    """Convert integer raw signal value to engineering physical value."""
    return raw_value * scale + offset


def compute_can_crc15_from_bits(bits: Iterable[int]) -> int:
    """Compute Bosch CAN 2.0 15-bit CRC (polynomial 0x4599) over unstuffed frame bits."""
    crc = 0
    for bit in bits:
        b = 1 if bit else 0
        crc_nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if crc_nxt:
            crc ^= CAN_CRC15_POLY
    return crc


def compute_frame_crc15(frame: CanFrame) -> int:
    """Build unstuffed CAN 2.0A/B bit sequence (SOF..Data) and compute its CRC-15."""
    bits = [0]  # SOF (dominant 0)
    if frame.is_extended_id:
        base_id = (frame.arbitration_id >> 18) & 0x7FF
        ext_id = frame.arbitration_id & 0x3FFFF
        for s in range(10, -1, -1):
            bits.append((base_id >> s) & 1)
        bits.extend([1, 1])  # SRR=1, IDE=1
        for s in range(17, -1, -1):
            bits.append((ext_id >> s) & 1)
        bits.extend([1 if frame.is_remote_frame else 0, 0, 0])  # RTR, r1, r0
    else:
        for s in range(10, -1, -1):
            bits.append((frame.arbitration_id >> s) & 1)
        bits.extend([1 if frame.is_remote_frame else 0, 0, 0])  # RTR, IDE=0, r0

    for s in range(3, -1, -1):
        bits.append((frame.dlc >> s) & 1)

    if not frame.is_remote_frame:
        for byte in frame.data:
            for s in range(7, -1, -1):
                bits.append((byte >> s) & 1)

    return compute_can_crc15_from_bits(bits)
