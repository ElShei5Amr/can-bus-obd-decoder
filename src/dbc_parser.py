"""Vector DBC file parser and CAN 2.0A/2.0B signal encoder/decoder."""

from __future__ import annotations

from dataclasses import dataclass, field
import re
from typing import Dict, Iterable, List, Mapping, Optional, Tuple, Union

from can_frame import (
    MAX_CAN_DLC,
    MAX_EXT_ID,
    MAX_STD_ID,
    ByteOrder,
    CanFrame,
    decode_physical,
    encode_physical,
    extract_raw_bits,
    insert_raw_bits,
)

EXTENDED_ID_FLAG = 0x80000000
INDEPENDENT_SIG_MSG_ID = 0xC0000000

_BO_RE = re.compile(
    r"^\s*BO_\s+(?P<raw_id>\d+)\s+(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*:\s*"
    r"(?P<dlc>\d+)\s+(?P<sender>[A-Za-z_][A-Za-z0-9_]*)\s*$"
)
_SG_RE = re.compile(
    r"^\s*SG_\s+(?P<name>[A-Za-z_][A-Za-z0-9_]*)"
    r"(?:\s+(?P<mux>M|m\d+))?\s*:\s*"
    r"(?P<start>\d+)\|(?P<length>\d+)@(?P<endian>[01])(?P<sign>[+-])\s+"
    r"\((?P<scale>[^,]+),(?P<offset>[^)]+)\)\s+"
    r"\[(?P<min>[^|]+)\|(?P<max>[^\]]+)\]\s+"
    r'"(?P<unit>[^"]*)"\s+(?P<receivers>.+?)\s*$'
)
_VAL_HEADER_RE = re.compile(
    r"^\s*VAL_\s+(?P<raw_id>\d+)\s+(?P<sig_name>[A-Za-z_][A-Za-z0-9_]*)\s+(?P<body>.+?)\s*;\s*$"
)
_VAL_PAIR_RE = re.compile(r'(-?\d+)\s+"([^"]*)"')


def _split_dbc_id(raw_id: int) -> Tuple[int, bool]:
    """Decode DBC 32-bit message ID into (arbitration_id, is_extended_id)."""
    is_ext = bool(raw_id & EXTENDED_ID_FLAG)
    arb_id = raw_id & MAX_EXT_ID if is_ext else raw_id
    limit = MAX_EXT_ID if is_ext else MAX_STD_ID
    if arb_id < 0 or arb_id > limit:
        raise ValueError(f"Invalid DBC CAN ID {raw_id} (decoded 0x{arb_id:X}).")
    return arb_id, is_ext


@dataclass(frozen=True)
class DbcSignal:
    """Signal definition parsed from a Vector DBC SG_ line."""

    name: str
    start_bit: int
    length: int
    byte_order: ByteOrder
    is_signed: bool
    scale: float
    offset: float
    minimum: float
    maximum: float
    unit: str = ""
    receivers: Tuple[str, ...] = ()
    is_multiplexor: bool = False
    multiplexer_id: Optional[int] = None
    choices: Dict[int, str] = field(default_factory=dict)

    def decode(self, payload: bytes, decode_choices: bool = False) -> Union[float, int, str]:
        """Decode raw CAN payload bytes into physical value (or enum choice label)."""
        raw = extract_raw_bits(
            payload,
            start_bit=self.start_bit,
            length=self.length,
            byte_order=self.byte_order,
            is_signed=self.is_signed,
        )
        if decode_choices and raw in self.choices:
            return self.choices[raw]
        return decode_physical(raw, self.scale, self.offset)

    def encode_into(self, payload: bytearray, value: Union[float, int, str]) -> None:
        """Encode physical value (or choice label) into mutable CAN payload bytes."""
        if isinstance(value, str):
            matches = [k for k, label in self.choices.items() if label == value]
            if not matches:
                raise ValueError(f"Unknown choice label {value!r} for signal {self.name!r}.")
            raw = matches[0]
        else:
            raw = encode_physical(
                float(value),
                scale=self.scale,
                offset=self.offset,
                is_signed=self.is_signed,
                length=self.length,
            )
        insert_raw_bits(
            payload,
            raw_value=raw,
            start_bit=self.start_bit,
            length=self.length,
            byte_order=self.byte_order,
            is_signed=self.is_signed,
        )


@dataclass
class DbcMessage:
    """CAN message definition holding signals and encode/decode helpers."""

    arbitration_id: int
    name: str
    dlc: int
    sender: str
    is_extended_id: bool = False
    signals: Dict[str, DbcSignal] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not 0 <= self.dlc <= MAX_CAN_DLC:
            raise ValueError(f"Classic CAN DBC message DLC must be 0..8, got {self.dlc}.")

    @property
    def key(self) -> Tuple[int, bool]:
        return (self.arbitration_id, self.is_extended_id)

    @property
    def multiplexor(self) -> Optional[DbcSignal]:
        for sig in self.signals.values():
            if sig.is_multiplexor:
                return sig
        return None

    def decode(
        self, frame: CanFrame, decode_choices: bool = False
    ) -> Dict[str, Union[float, int, str]]:
        """Decode all active signals in a CanFrame according to this message layout."""
        if frame.is_remote_frame:
            raise ValueError(f"Cannot decode signals from remote frame 0x{frame.arbitration_id:X}.")
        if (frame.arbitration_id, frame.is_extended_id) != self.key:
            raise ValueError(
                f"Frame ID 0x{frame.arbitration_id:X} (ext={frame.is_extended_id}) "
                f"does not match message {self.name!r} (0x{self.arbitration_id:X}, ext={self.is_extended_id})."
            )

        decoded: Dict[str, Union[float, int, str]] = {}
        mux_sig = self.multiplexor
        active_mux_id: Optional[int] = None

        if mux_sig is not None:
            raw_mux = extract_raw_bits(
                frame.data,
                start_bit=mux_sig.start_bit,
                length=mux_sig.length,
                byte_order=mux_sig.byte_order,
                is_signed=mux_sig.is_signed,
            )
            active_mux_id = raw_mux
            decoded[mux_sig.name] = (
                mux_sig.choices[raw_mux]
                if (decode_choices and raw_mux in mux_sig.choices)
                else decode_physical(raw_mux, mux_sig.scale, mux_sig.offset)
            )

        for sig in self.signals.values():
            if sig.is_multiplexor:
                continue
            if sig.multiplexer_id is not None and sig.multiplexer_id != active_mux_id:
                continue
            decoded[sig.name] = sig.decode(frame.data, decode_choices=decode_choices)

        return decoded

    def encode(
        self,
        values: Mapping[str, Union[float, int, str]],
        timestamp_s: float = 0.0,
    ) -> CanFrame:
        """Pack signal values into a CanFrame with this message's arbitration ID and DLC."""
        payload = bytearray(self.dlc)
        mux_sig = self.multiplexor
        active_mux_id: Optional[int] = None

        if mux_sig is not None:
            if mux_sig.name not in values:
                raise ValueError(
                    f"Multiplexed message {self.name!r} requires multiplexor {mux_sig.name!r}."
                )
            mux_val = values[mux_sig.name]
            mux_sig.encode_into(payload, mux_val)
            active_mux_id = extract_raw_bits(
                bytes(payload),
                start_bit=mux_sig.start_bit,
                length=mux_sig.length,
                byte_order=mux_sig.byte_order,
                is_signed=mux_sig.is_signed,
            )

        for name, val in values.items():
            if name not in self.signals:
                raise KeyError(f"Signal {name!r} not defined in message {self.name!r}.")
            sig = self.signals[name]
            if sig.is_multiplexor:
                continue
            if sig.multiplexer_id is not None and sig.multiplexer_id != active_mux_id:
                raise ValueError(
                    f"Signal {name!r} requires mux={sig.multiplexer_id}, active mux={active_mux_id}."
                )
            sig.encode_into(payload, val)

        return CanFrame(
            arbitration_id=self.arbitration_id,
            data=bytes(payload),
            is_extended_id=self.is_extended_id,
            timestamp_s=timestamp_s,
        )


class DbcDatabase:
    """In-memory DBC catalog indexed by (arbitration_id, is_extended_id) and message name."""

    def __init__(self, messages: Iterable[DbcMessage] = ()) -> None:
        self._by_key: Dict[Tuple[int, bool], DbcMessage] = {}
        self._by_name: Dict[str, DbcMessage] = {}
        for msg in messages:
            self.add_message(msg)

    def add_message(self, message: DbcMessage) -> None:
        self._by_key[message.key] = message
        self._by_name[message.name] = message

    @property
    def messages(self) -> List[DbcMessage]:
        return list(self._by_key.values())

    def get_by_id(self, arbitration_id: int, is_extended_id: bool = False) -> DbcMessage:
        key = (arbitration_id, is_extended_id)
        if key not in self._by_key:
            raise KeyError(f"Unknown CAN message 0x{arbitration_id:X} (ext={is_extended_id}).")
        return self._by_key[key]

    def get_by_name(self, name: str) -> DbcMessage:
        if name not in self._by_name:
            raise KeyError(f"Unknown DBC message {name!r}.")
        return self._by_name[name]

    def decode_frame(
        self, frame: CanFrame, decode_choices: bool = False
    ) -> Tuple[str, Dict[str, Union[float, int, str]]]:
        """Decode a CanFrame into (message_name, {signal_name: value})."""
        msg = self.get_by_id(frame.arbitration_id, frame.is_extended_id)
        return msg.name, msg.decode(frame, decode_choices=decode_choices)

    def encode_message(
        self,
        identifier: Union[str, int],
        values: Mapping[str, Union[float, int, str]],
        is_extended_id: bool = False,
        timestamp_s: float = 0.0,
    ) -> CanFrame:
        """Encode signal dictionary into a CanFrame by message name or arbitration ID."""
        msg = (
            self.get_by_name(identifier)
            if isinstance(identifier, str)
            else self.get_by_id(identifier, is_extended_id=is_extended_id)
        )
        return msg.encode(values, timestamp_s=timestamp_s)

    def decode_candump_lines(
        self, lines: Iterable[str], decode_choices: bool = False, ignore_unknown: bool = True
    ) -> List[Tuple[float, str, Dict[str, Union[float, int, str]]]]:
        """Decode an iterable of candump log lines into (timestamp_s, msg_name, signals)."""
        results: List[Tuple[float, str, Dict[str, Union[float, int, str]]]] = []
        for raw_line in lines:
            stripped = raw_line.strip()
            if not stripped:
                continue
            _, frame = CanFrame.from_candump_line(stripped)
            if frame.is_remote_frame:
                continue
            if (frame.arbitration_id, frame.is_extended_id) not in self._by_key:
                if ignore_unknown:
                    continue
            msg_name, signals = self.decode_frame(frame, decode_choices=decode_choices)
            results.append((frame.timestamp_s, msg_name, signals))
        return results


def parse_dbc(dbc_text: str) -> DbcDatabase:
    """Parse a Vector DBC text specification into a DbcDatabase."""
    db = DbcDatabase()
    current_msg: Optional[DbcMessage] = None
    skip_independent = False

    for line in dbc_text.splitlines():
        stripped = line.strip()
        if not stripped:
            continue

        bo_match = _BO_RE.match(stripped)
        if bo_match:
            raw_id = int(bo_match.group("raw_id"))
            if raw_id == INDEPENDENT_SIG_MSG_ID:
                current_msg = None
                skip_independent = True
                continue
            skip_independent = False
            arb_id, is_ext = _split_dbc_id(raw_id)
            current_msg = DbcMessage(
                arbitration_id=arb_id,
                name=bo_match.group("name"),
                dlc=int(bo_match.group("dlc")),
                sender=bo_match.group("sender"),
                is_extended_id=is_ext,
            )
            db.add_message(current_msg)
            continue

        sg_match = _SG_RE.match(stripped)
        if sg_match:
            if skip_independent:
                continue
            if current_msg is None:
                raise ValueError(f"Signal definition outside BO_ message block: {stripped!r}")
            mux_raw = sg_match.group("mux")
            is_mux = mux_raw == "M"
            mux_id = int(mux_raw[1:]) if (mux_raw and mux_raw.startswith("m")) else None
            byte_order = (
                ByteOrder.LITTLE_ENDIAN
                if sg_match.group("endian") == "1"
                else ByteOrder.BIG_ENDIAN
            )
            receivers = tuple(
                r.strip() for r in sg_match.group("receivers").split(",") if r.strip()
            )
            sig = DbcSignal(
                name=sg_match.group("name"),
                start_bit=int(sg_match.group("start")),
                length=int(sg_match.group("length")),
                byte_order=byte_order,
                is_signed=sg_match.group("sign") == "-",
                scale=float(sg_match.group("scale")),
                offset=float(sg_match.group("offset")),
                minimum=float(sg_match.group("min")),
                maximum=float(sg_match.group("max")),
                unit=sg_match.group("unit"),
                receivers=receivers,
                is_multiplexor=is_mux,
                multiplexer_id=mux_id,
            )
            current_msg.signals[sig.name] = sig
            continue

        val_match = _VAL_HEADER_RE.match(stripped)
        if val_match:
            raw_id = int(val_match.group("raw_id"))
            arb_id, is_ext = _split_dbc_id(raw_id)
            sig_name = val_match.group("sig_name")
            msg = db.get_by_id(arb_id, is_extended_id=is_ext)
            if sig_name not in msg.signals:
                raise KeyError(f"VAL_ references unknown signal {sig_name!r} in {msg.name!r}.")
            choices = {
                int(k): label for k, label in _VAL_PAIR_RE.findall(val_match.group("body"))
            }
            msg.signals[sig_name].choices.update(choices)

    return db
