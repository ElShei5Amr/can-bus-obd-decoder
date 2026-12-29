"""SAE J1979 OBD-II PID diagnostic encoder/decoder, DTC codec, and virtual ECU."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set

from can_frame import CanFrame

OBD_FUNCTIONAL_REQ_ID = 0x7DF
OBD_ECU_REQ_ID = 0x7E0
OBD_ECU_RESP_ID = 0x7E8

SERVICE_CURRENT_DATA = 0x01
SERVICE_SHOW_DTCS = 0x03
SERVICE_CLEAR_DTCS = 0x04
SERVICE_NEGATIVE_RESPONSE = 0x7F

NRC_SERVICE_NOT_SUPPORTED = 0x11
NRC_REQUEST_OUT_OF_RANGE = 0x31

_DTC_PREFIX_MAP = {0: "P", 1: "C", 2: "B", 3: "U"}
_DTC_PREFIX_INV = {v: k for k, v in _DTC_PREFIX_MAP.items()}


@dataclass(frozen=True)
class PidDefinition:
    """Metadata and encoder/decoder formulas for a Mode 01 OBD-II PID."""

    pid: int
    name: str
    unit: str
    num_bytes: int
    encode_fn: Callable[[float], bytes]
    decode_fn: Callable[[bytes], float]


def _clamp_byte(val: float) -> int:
    return max(0, min(255, int(round(val))))


def _clamp_u16(val: float) -> int:
    return max(0, min(65535, int(round(val))))


PID_REGISTRY: Dict[int, PidDefinition] = {
    0x04: PidDefinition(
        pid=0x04,
        name="engine_load_pct",
        unit="%",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v * 255.0 / 100.0)]),
        decode_fn=lambda b: b[0] * 100.0 / 255.0,
    ),
    0x05: PidDefinition(
        pid=0x05,
        name="coolant_temp_c",
        unit="C",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v + 40.0)]),
        decode_fn=lambda b: float(b[0]) - 40.0,
    ),
    0x0C: PidDefinition(
        pid=0x0C,
        name="engine_rpm",
        unit="rpm",
        num_bytes=2,
        encode_fn=lambda v: _clamp_u16(v * 4.0).to_bytes(2, "big"),
        decode_fn=lambda b: ((b[0] << 8) | b[1]) / 4.0,
    ),
    0x0D: PidDefinition(
        pid=0x0D,
        name="vehicle_speed_kph",
        unit="km/h",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v)]),
        decode_fn=lambda b: float(b[0]),
    ),
    0x0F: PidDefinition(
        pid=0x0F,
        name="intake_air_temp_c",
        unit="C",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v + 40.0)]),
        decode_fn=lambda b: float(b[0]) - 40.0,
    ),
    0x10: PidDefinition(
        pid=0x10,
        name="maf_airflow_gps",
        unit="g/s",
        num_bytes=2,
        encode_fn=lambda v: _clamp_u16(v * 100.0).to_bytes(2, "big"),
        decode_fn=lambda b: ((b[0] << 8) | b[1]) / 100.0,
    ),
    0x11: PidDefinition(
        pid=0x11,
        name="throttle_pos_pct",
        unit="%",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v * 255.0 / 100.0)]),
        decode_fn=lambda b: b[0] * 100.0 / 255.0,
    ),
    0x2F: PidDefinition(
        pid=0x2F,
        name="fuel_level_pct",
        unit="%",
        num_bytes=1,
        encode_fn=lambda v: bytes([_clamp_byte(v * 255.0 / 100.0)]),
        decode_fn=lambda b: b[0] * 100.0 / 255.0,
    ),
    0x42: PidDefinition(
        pid=0x42,
        name="control_module_voltage_v",
        unit="V",
        num_bytes=2,
        encode_fn=lambda v: _clamp_u16(v * 1000.0).to_bytes(2, "big"),
        decode_fn=lambda b: ((b[0] << 8) | b[1]) / 1000.0,
    ),
}


def encode_supported_pid_bitmask(supported_pids: Iterable[int], base_pid: int) -> bytes:
    """Encode 4-byte SAE J1979 supported-PID bitmask for base_pid (0x00, 0x20, 0x40...)."""
    if base_pid % 0x20 != 0:
        raise ValueError("base_pid must be a multiple of 0x20 (0x00, 0x20, 0x40, ...).")
    mask = 0
    for pid in supported_pids:
        offset = pid - base_pid
        if 1 <= offset <= 32:
            mask |= 1 << (32 - offset)
    return mask.to_bytes(4, "big")


def decode_supported_pid_bitmask(data: bytes, base_pid: int) -> List[int]:
    """Decode 4-byte SAE J1979 supported-PID bitmask into sorted PID integers."""
    if len(data) < 4:
        raise ValueError("Supported-PID bitmask requires at least 4 bytes.")
    if base_pid % 0x20 != 0:
        raise ValueError("base_pid must be a multiple of 0x20.")
    mask = int.from_bytes(data[:4], "big")
    return [base_pid + offset for offset in range(1, 33) if mask & (1 << (32 - offset))]


def encode_dtc(code: str) -> bytes:
    """Encode a 5-character SAE J2012 DTC (e.g. 'P0300', 'C0035') into 2 bytes."""
    cleaned = code.strip().upper()
    if len(cleaned) != 5 or cleaned[0] not in _DTC_PREFIX_INV:
        raise ValueError(f"Invalid DTC string {code!r}.")
    prefix_bits = _DTC_PREFIX_INV[cleaned[0]] << 6
    try:
        second_digit = int(cleaned[1], 16)
        third_fourth = int(cleaned[2:4], 16)
        fifth_digit = int(cleaned[4], 16)
    except ValueError as exc:
        raise ValueError(f"Invalid hex digits in DTC {code!r}.") from exc
    if second_digit > 3:
        raise ValueError(f"Second DTC digit must be 0..3, got {cleaned[1]!r}.")
    b0 = prefix_bits | (second_digit << 4) | ((third_fourth >> 4) & 0x0F)
    b1 = ((third_fourth & 0x0F) << 4) | (fifth_digit & 0x0F)
    return bytes([b0, b1])


def decode_dtc(pair: bytes) -> str:
    """Decode 2 bytes into a 5-character SAE J2012 DTC string (or 'P0000' if zero)."""
    if len(pair) != 2:
        raise ValueError("DTC requires exactly 2 bytes.")
    b0, b1 = pair[0], pair[1]
    prefix = _DTC_PREFIX_MAP[(b0 >> 6) & 0x03]
    d1 = (b0 >> 4) & 0x03
    d2 = b0 & 0x0F
    d3 = (b1 >> 4) & 0x0F
    d4 = b1 & 0x0F
    return f"{prefix}{d1:X}{d2:X}{d3:X}{d4:X}"


@dataclass
class VehicleTelemetryState:
    """Live powertrain/chassis values exposed by the virtual OBD-II ECU."""

    engine_load_pct: float = 28.0
    coolant_temp_c: float = 88.0
    engine_rpm: float = 2150.0
    vehicle_speed_kph: float = 64.0
    intake_air_temp_c: float = 31.0
    maf_airflow_gps: float = 14.25
    throttle_pos_pct: float = 22.5
    fuel_level_pct: float = 68.0
    control_module_voltage_v: float = 14.15
    dtcs: List[str] = field(default_factory=list)


class VirtualObdEcu:
    """Single-frame ISO 15765-4 CAN OBD-II ECU responder (modes 0x01, 0x03, 0x04)."""

    def __init__(
        self,
        state: Optional[VehicleTelemetryState] = None,
        response_id: int = OBD_ECU_RESP_ID,
        supported_pids: Optional[Sequence[int]] = None,
    ) -> None:
        self.state = state or VehicleTelemetryState()
        self.response_id = response_id
        self.supported_pids: Set[int] = set(
            supported_pids if supported_pids is not None else PID_REGISTRY.keys()
        )
        if any(0x21 <= p <= 0x40 for p in self.supported_pids):
            self.supported_pids.add(0x20)
        if any(0x41 <= p <= 0x60 for p in self.supported_pids):
            self.supported_pids.add(0x40)

    def _pad_iso_tp_single_frame(self, payload: bytes, pad_byte: int = 0xAA) -> bytes:
        if len(payload) > 7:
            raise ValueError("Single-frame OBD-II response payload cannot exceed 7 bytes.")
        frame_bytes = bytes([len(payload)]) + payload
        return frame_bytes + bytes([pad_byte]) * (8 - len(frame_bytes))

    def _negative_response(self, service: int, nrc: int, timestamp_s: float) -> CanFrame:
        return CanFrame(
            arbitration_id=self.response_id,
            data=self._pad_iso_tp_single_frame(bytes([SERVICE_NEGATIVE_RESPONSE, service, nrc])),
            timestamp_s=timestamp_s,
        )

    def handle_request(self, request: CanFrame) -> Optional[CanFrame]:
        """Process an OBD-II CAN request frame and return the ECU CanFrame response."""
        if request.is_extended_id or request.is_remote_frame:
            return None
        if request.arbitration_id not in (OBD_FUNCTIONAL_REQ_ID, OBD_ECU_REQ_ID):
            return None
        if len(request.data) < 2:
            return None

        pci_len = request.data[0]
        if pci_len < 1 or pci_len > 7 or len(request.data) < 1 + pci_len:
            return None

        req_payload = request.data[1 : 1 + pci_len]
        service = req_payload[0]

        if service == SERVICE_CURRENT_DATA:
            if len(req_payload) < 2:
                return self._negative_response(service, NRC_REQUEST_OUT_OF_RANGE, request.timestamp_s)
            pid = req_payload[1]
            if pid in (0x00, 0x20, 0x40):
                all_supported = set(self.supported_pids) | {0x00}
                mask_bytes = encode_supported_pid_bitmask(all_supported, pid)
                resp = bytes([service + 0x40, pid]) + mask_bytes
                return CanFrame(
                    arbitration_id=self.response_id,
                    data=self._pad_iso_tp_single_frame(resp),
                    timestamp_s=request.timestamp_s,
                )
            if pid not in self.supported_pids or pid not in PID_REGISTRY:
                return self._negative_response(service, NRC_REQUEST_OUT_OF_RANGE, request.timestamp_s)
            defn = PID_REGISTRY[pid]
            val = float(getattr(self.state, defn.name))
            resp = bytes([service + 0x40, pid]) + defn.encode_fn(val)
            return CanFrame(
                arbitration_id=self.response_id,
                data=self._pad_iso_tp_single_frame(resp),
                timestamp_s=request.timestamp_s,
            )

        if service == SERVICE_SHOW_DTCS:
            dtcs = self.state.dtcs[:2]
            body = bytearray([service + 0x40, len(dtcs)])
            for code in dtcs:
                body.extend(encode_dtc(code))
            return CanFrame(
                arbitration_id=self.response_id,
                data=self._pad_iso_tp_single_frame(bytes(body)),
                timestamp_s=request.timestamp_s,
            )

        if service == SERVICE_CLEAR_DTCS:
            self.state.dtcs.clear()
            return CanFrame(
                arbitration_id=self.response_id,
                data=self._pad_iso_tp_single_frame(bytes([service + 0x40])),
                timestamp_s=request.timestamp_s,
            )

        return self._negative_response(service, NRC_SERVICE_NOT_SUPPORTED, request.timestamp_s)


@dataclass(frozen=True)
class DecodedObdReading:
    """Decoded Mode 01 PID telemetry reading."""

    pid: int
    name: str
    value: float
    unit: str


class ObdDiagnosticClient:
    """Stateless OBD-II request builder and response decoder."""

    @staticmethod
    def build_pid_request(
        pid: int, arbitration_id: int = OBD_FUNCTIONAL_REQ_ID, timestamp_s: float = 0.0
    ) -> CanFrame:
        payload = bytes([0x02, SERVICE_CURRENT_DATA, pid & 0xFF, 0x55, 0x55, 0x55, 0x55, 0x55])
        return CanFrame(arbitration_id=arbitration_id, data=payload, timestamp_s=timestamp_s)

    @staticmethod
    def build_dtc_request(
        clear: bool = False,
        arbitration_id: int = OBD_FUNCTIONAL_REQ_ID,
        timestamp_s: float = 0.0,
    ) -> CanFrame:
        service = SERVICE_CLEAR_DTCS if clear else SERVICE_SHOW_DTCS
        payload = bytes([0x01, service, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55])
        return CanFrame(arbitration_id=arbitration_id, data=payload, timestamp_s=timestamp_s)

    @staticmethod
    def decode_pid_response(frame: CanFrame) -> DecodedObdReading:
        if len(frame.data) < 4:
            raise ValueError("OBD-II response frame too short.")
        pci_len = frame.data[0]
        body = frame.data[1 : 1 + pci_len]
        if body[0] == SERVICE_NEGATIVE_RESPONSE:
            raise ValueError(
                f"ECU negative response for service 0x{body[1]:02X}: NRC 0x{body[2]:02X}."
            )
        if body[0] != SERVICE_CURRENT_DATA + 0x40:
            raise ValueError(f"Expected Mode 01 response (0x41), got 0x{body[0]:02X}.")
        pid = body[1]
        if pid not in PID_REGISTRY:
            raise KeyError(f"Unsupported Mode 01 PID 0x{pid:02X} in decoder.")
        defn = PID_REGISTRY[pid]
        raw_bytes = body[2 : 2 + defn.num_bytes]
        if len(raw_bytes) < defn.num_bytes:
            raise ValueError(f"PID 0x{pid:02X} expected {defn.num_bytes} bytes, got {len(raw_bytes)}.")
        return DecodedObdReading(
            pid=pid,
            name=defn.name,
            value=defn.decode_fn(raw_bytes),
            unit=defn.unit,
        )

    @staticmethod
    def decode_dtc_response(frame: CanFrame) -> List[str]:
        pci_len = frame.data[0]
        body = frame.data[1 : 1 + pci_len]
        if body[0] != SERVICE_SHOW_DTCS + 0x40:
            raise ValueError(f"Expected Mode 03 response (0x43), got 0x{body[0]:02X}.")
        count = body[1]
        codes: List[str] = []
        for idx in range(count):
            start = 2 + idx * 2
            if start + 2 <= len(body):
                code = decode_dtc(body[start : start + 2])
                if code != "P0000":
                    codes.append(code)
        return codes
