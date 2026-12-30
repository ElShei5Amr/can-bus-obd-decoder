"""Command-line decoder for SocketCAN candump logs, DBC signals, CRC-15, and OBD-II queries."""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, List, Optional, Sequence, TextIO, Union

if __package__ is None or __package__ == "":
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from can_frame import CanFrame, compute_frame_crc15  # noqa: E402
from dbc_parser import parse_dbc  # noqa: E402
from isotp import reassemble_isotp_frames, segment_isotp_frames  # noqa: E402
from obd2_simulator import (  # noqa: E402
    OBD_ECU_RESP_ID,
    ObdDiagnosticClient,
    VehicleTelemetryState,
    VirtualObdEcu,
)


def decode_candump_to_records(
    dbc_text: str,
    candump_lines: Sequence[str],
    decode_choices: bool = True,
    include_crc15: bool = False,
) -> List[Dict[str, object]]:
    """Decode candump lines against a DBC text into structured dictionary records."""
    db = parse_dbc(dbc_text)
    records: List[Dict[str, object]] = []

    for raw_line in candump_lines:
        stripped = raw_line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        iface, frame = CanFrame.from_candump_line(stripped)
        if frame.is_remote_frame:
            continue
        try:
            msg_name, signals = db.decode_frame(frame, decode_choices=decode_choices)
        except KeyError:
            continue

        entry: Dict[str, object] = {
            "timestamp_s": round(frame.timestamp_s, 6),
            "channel": iface,
            "arbitration_id": f"0x{frame.arbitration_id:X}",
            "is_extended_id": frame.is_extended_id,
            "message": msg_name,
            "signals": signals,
        }
        if include_crc15:
            entry["crc15"] = f"0x{compute_frame_crc15(frame):04X}"
        records.append(entry)

    return records


def query_virtual_obd_pids(
    pids: Sequence[int],
    state: Optional[VehicleTelemetryState] = None,
    vin: str = "WBA3A5C55CF256891",
    include_dtcs: bool = True,
    include_vin: bool = True,
) -> Dict[str, object]:
    """Run an offline diagnostic poll against VirtualObdEcu and return decoded summary."""
    ecu = VirtualObdEcu(state or VehicleTelemetryState())
    client = ObdDiagnosticClient()

    readings: List[Dict[str, Union[int, float, str]]] = []
    for pid in pids:
        resp = ecu.handle_request(client.build_pid_request(pid))
        if resp is None:
            continue
        decoded = client.decode_pid_response(resp)
        readings.append(
            {
                "pid": f"0x{decoded.pid:02X}",
                "name": decoded.name,
                "value": round(decoded.value, 4),
                "unit": decoded.unit,
            }
        )

    result: Dict[str, object] = {"readings": readings}
    if include_dtcs:
        dtc_resp = ecu.handle_request(client.build_dtc_request(clear=False))
        result["dtcs"] = client.decode_dtc_response(dtc_resp) if dtc_resp else []

    if include_vin:
        pdu = bytes([0x49, 0x02, 0x01]) + vin.encode("ascii")
        iso_frames = segment_isotp_frames(pdu, arbitration_id=OBD_ECU_RESP_ID)
        reassembled = reassemble_isotp_frames(iso_frames)
        result["vin"] = reassembled[3:].decode("ascii")
        result["vin_isotp_frames"] = len(iso_frames)

    return result


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="can-bus-obd-decoder",
        description="Decode CAN 2.0A/2.0B candump logs with DBC files or run virtual OBD-II diagnostics.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    dec = sub.add_parser("decode", help="Decode a SocketCAN candump log using a DBC file.")
    dec.add_argument("--dbc", required=True, help="Path to Vector .dbc file.")
    dec.add_argument("--log", required=True, help="Path to SocketCAN candump log file.")
    dec.add_argument("--raw-choices", action="store_true", help="Do not map VAL_ enum labels.")
    dec.add_argument("--crc", action="store_true", help="Include computed Bosch CAN CRC-15.")
    dec.add_argument("--format", choices=("json", "text"), default="text")

    obd = sub.add_parser("obd-poll", help="Poll the virtual OBD-II ECU for Mode 01 PIDs & DTCs.")
    obd.add_argument(
        "--pids",
        default="0x0C,0x0D,0x05,0x10,0x11,0x42",
        help="Comma-separated Mode 01 PID hex values (default: 0x0C,0x0D,0x05,0x10,0x11,0x42).",
    )
    obd.add_argument("--rpm", type=float, default=2150.0, help="Simulated engine RPM.")
    obd.add_argument("--speed", type=float, default=64.0, help="Simulated vehicle speed [km/h].")
    obd.add_argument("--dtcs", default="", help="Comma-separated stored DTCs (e.g. P0300,C0035).")
    obd.add_argument("--format", choices=("json", "text"), default="text")

    return parser


def main(argv: Optional[Sequence[str]] = None, stdout: Optional[TextIO] = None) -> int:
    out = stdout if stdout is not None else sys.stdout
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "decode":
        with open(args.dbc, "r", encoding="utf-8") as f_dbc:
            dbc_text = f_dbc.read()
        with open(args.log, "r", encoding="utf-8") as f_log:
            lines = f_log.readlines()

        records = decode_candump_to_records(
            dbc_text,
            lines,
            decode_choices=not args.raw_choices,
            include_crc15=args.crc,
        )
        if args.format == "json":
            out.write(json.dumps(records, indent=2) + "\n")
        else:
            for rec in records:
                crc_part = f" crc={rec['crc15']}" if "crc15" in rec else ""
                out.write(
                    f"[{rec['timestamp_s']:.6f}] {rec['channel']} {rec['arbitration_id']} "
                    f"{rec['message']}{crc_part}: {rec['signals']}\n"
                )
        return 0

    if args.command == "obd-poll":
        pids = [int(tok.strip(), 16) for tok in args.pids.split(",") if tok.strip()]
        dtcs = [tok.strip().upper() for tok in args.dtcs.split(",") if tok.strip()]
        state = VehicleTelemetryState(engine_rpm=args.rpm, vehicle_speed_kph=args.speed, dtcs=dtcs)
        summary = query_virtual_obd_pids(pids=pids, state=state)
        if args.format == "json":
            out.write(json.dumps(summary, indent=2) + "\n")
        else:
            for item in summary["readings"]:  # type: ignore[index]
                out.write(f"{item['pid']} {item['name']}: {item['value']} {item['unit']}\n")
            out.write(f"DTCs: {summary['dtcs']} | VIN: {summary['vin']}\n")
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
