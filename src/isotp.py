"""ISO 15765-2 (ISO-TP) CAN transport segmentation, reassembly, and flow control."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Iterable, List, Optional

from can_frame import CanFrame

MAX_ISOTP_PAYLOAD = 4095


class IsoTpFrameType(IntEnum):
    """Upper nibble (bits 7..4) of ISO-TP PCI byte 0."""

    SINGLE = 0x0
    FIRST = 0x1
    CONSECUTIVE = 0x2
    FLOW_CONTROL = 0x3


class FlowStatus(IntEnum):
    """ISO-TP Flow Control status values."""

    CONTINUE_TO_SEND = 0x0
    WAIT = 0x1
    OVERFLOW = 0x2


@dataclass(frozen=True)
class FlowControlConfig:
    """ISO 15765-2 Flow Control parameters."""

    status: FlowStatus = FlowStatus.CONTINUE_TO_SEND
    block_size: int = 0  # 0 means send all remaining frames without pausing
    st_min_ms: int = 0   # Minimum separation time [0..127 ms]

    def __post_init__(self) -> None:
        if not 0 <= self.block_size <= 255:
            raise ValueError("block_size must be in 0..255.")
        if not 0 <= self.st_min_ms <= 127:
            raise ValueError("st_min_ms must be in 0..127 ms.")

    def to_frame(
        self, arbitration_id: int, pad_byte: int = 0xAA, timestamp_s: float = 0.0
    ) -> CanFrame:
        """Encode Flow Control frame (PCI 0x30..0x32)."""
        pci0 = (IsoTpFrameType.FLOW_CONTROL << 4) | (int(self.status) & 0x0F)
        data = bytes([pci0, self.block_size, self.st_min_ms]) + bytes([pad_byte]) * 5
        return CanFrame(arbitration_id=arbitration_id, data=data, timestamp_s=timestamp_s)

    @classmethod
    def from_frame(cls, frame: CanFrame) -> "FlowControlConfig":
        """Decode an ISO-TP Flow Control CAN frame."""
        if len(frame.data) < 3:
            raise ValueError("Flow Control frame requires at least 3 data bytes.")
        pci_type = (frame.data[0] >> 4) & 0x0F
        if pci_type != IsoTpFrameType.FLOW_CONTROL:
            raise ValueError(f"Expected Flow Control PCI (0x3), got 0x{pci_type:X}.")
        status = FlowStatus(frame.data[0] & 0x0F)
        return cls(status=status, block_size=frame.data[1], st_min_ms=frame.data[2])


def segment_isotp_frames(
    payload: bytes,
    arbitration_id: int,
    is_extended_id: bool = False,
    pad_byte: Optional[int] = 0xAA,
    start_timestamp_s: float = 0.0,
    dt_s: float = 0.001,
) -> List[CanFrame]:
    """Segment a payload (1..4095 bytes) into ISO-TP Single/First/Consecutive CAN frames."""
    if not isinstance(payload, (bytes, bytearray)):
        raise TypeError("payload must be bytes or bytearray.")
    raw = bytes(payload)
    length = len(raw)
    if length == 0 or length > MAX_ISOTP_PAYLOAD:
        raise ValueError(f"ISO-TP payload length must be 1..{MAX_ISOTP_PAYLOAD}, got {length}.")

    def _pad(chunk: bytes) -> bytes:
        if pad_byte is None or len(chunk) == 8:
            return chunk
        return chunk + bytes([pad_byte & 0xFF]) * (8 - len(chunk))

    if length <= 7:
        sf = bytes([(IsoTpFrameType.SINGLE << 4) | length]) + raw
        return [
            CanFrame(
                arbitration_id=arbitration_id,
                data=_pad(sf),
                is_extended_id=is_extended_id,
                timestamp_s=start_timestamp_s,
            )
        ]

    # Multi-frame: First Frame (2-byte PCI + 6 payload bytes) + Consecutive Frames (7 bytes each)
    pci0 = (IsoTpFrameType.FIRST << 4) | ((length >> 8) & 0x0F)
    pci1 = length & 0xFF
    frames: List[CanFrame] = [
        CanFrame(
            arbitration_id=arbitration_id,
            data=bytes([pci0, pci1]) + raw[:6],
            is_extended_id=is_extended_id,
            timestamp_s=start_timestamp_s,
        )
    ]

    offset = 6
    seq = 1
    frame_idx = 1
    while offset < length:
        chunk = raw[offset : offset + 7]
        cf_pci = (IsoTpFrameType.CONSECUTIVE << 4) | (seq & 0x0F)
        frames.append(
            CanFrame(
                arbitration_id=arbitration_id,
                data=_pad(bytes([cf_pci]) + chunk),
                is_extended_id=is_extended_id,
                timestamp_s=start_timestamp_s + frame_idx * dt_s,
            )
        )
        offset += 7
        seq = (seq + 1) & 0x0F
        frame_idx += 1

    return frames


class IsoTpReassembler:
    """Stateful ISO-TP frame reassembler verifying sequence numbers and total length."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self._expected_len = 0
        self._next_seq = 1
        self._in_progress = False

    def reset(self) -> None:
        """Clear any partial multi-frame transfer."""
        self._buffer.clear()
        self._expected_len = 0
        self._next_seq = 1
        self._in_progress = False

    @property
    def in_progress(self) -> bool:
        return self._in_progress

    def feed(self, frame: CanFrame) -> Optional[bytes]:
        """Feed one CAN frame; returns complete reassembled payload bytes when finished."""
        if frame.is_remote_frame or len(frame.data) == 0:
            raise ValueError("Cannot feed empty or remote frame to ISO-TP reassembler.")

        pci_type = (frame.data[0] >> 4) & 0x0F

        if pci_type == IsoTpFrameType.SINGLE:
            self.reset()
            sf_len = frame.data[0] & 0x0F
            if sf_len == 0 or sf_len > 7 or len(frame.data) < 1 + sf_len:
                raise ValueError(f"Invalid Single Frame length {sf_len}.")
            return bytes(frame.data[1 : 1 + sf_len])

        if pci_type == IsoTpFrameType.FIRST:
            if len(frame.data) < 8:
                raise ValueError("First Frame must contain 8 bytes.")
            total_len = ((frame.data[0] & 0x0F) << 8) | frame.data[1]
            if total_len < 8:
                raise ValueError(f"First Frame total length must be >= 8, got {total_len}.")
            self._buffer = bytearray(frame.data[2:8])
            self._expected_len = total_len
            self._next_seq = 1
            self._in_progress = True
            return None

        if pci_type == IsoTpFrameType.CONSECUTIVE:
            if not self._in_progress:
                raise ValueError("Received Consecutive Frame without active First Frame.")
            seq = frame.data[0] & 0x0F
            if seq != self._next_seq:
                expected = self._next_seq
                self.reset()
                raise ValueError(
                    f"ISO-TP sequence mismatch: expected {expected}, got {seq}."
                )
            remaining = self._expected_len - len(self._buffer)
            take = min(7, remaining)
            if len(frame.data) < 1 + take:
                self.reset()
                raise ValueError("Truncated Consecutive Frame payload.")
            self._buffer.extend(frame.data[1 : 1 + take])
            self._next_seq = (self._next_seq + 1) & 0x0F
            if len(self._buffer) == self._expected_len:
                completed = bytes(self._buffer)
                self.reset()
                return completed
            return None

        if pci_type == IsoTpFrameType.FLOW_CONTROL:
            return None

        raise ValueError(f"Unsupported ISO-TP PCI type 0x{pci_type:X}.")


def reassemble_isotp_frames(frames: Iterable[CanFrame]) -> bytes:
    """Reassemble a complete ISO-TP frame sequence into a single payload."""
    rx = IsoTpReassembler()
    for frame in frames:
        done = rx.feed(frame)
        if done is not None:
            return done
    raise ValueError("Incomplete ISO-TP frame sequence; transfer did not finish.")
