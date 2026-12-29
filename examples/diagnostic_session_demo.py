"""End-to-end demo: DBC candump decoding, OBD-II virtual ECU polling, and ISO-TP VIN transfer."""

from __future__ import annotations

import os
import sys

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT_DIR, "src"))

from can_frame import compute_frame_crc15  # noqa: E402
from dbc_parser import parse_dbc  # noqa: E402
from isotp import reassemble_isotp_frames, segment_isotp_frames  # noqa: E402
from obd2_simulator import (  # noqa: E402
    OBD_ECU_RESP_ID,
    ObdDiagnosticClient,
    VehicleTelemetryState,
    VirtualObdEcu,
    decode_supported_pid_bitmask,
)


def main() -> None:
    dbc_path = os.path.join(ROOT_DIR, "examples", "vehicle_powertrain.dbc")
    with open(dbc_path, "r", encoding="utf-8") as f:
        db = parse_dbc(f.read())

    print("=== 1. DBC Encode -> SocketCAN candump -> CRC-15 -> DBC Decode ===")
    frames = [
        db.encode_message(
            "ENGINE_STATUS",
            {"EngineRPM": 5420.5, "ThrottlePct": 72.0, "CoolantTempC": 91.0, "GearState": "THIRD", "TorqueNm": 185.5},
            timestamp_s=1.000,
        ),
        db.encode_message(
            "STEERING_AND_BRAKE",
            {"SteeringAngleDeg": -18.4, "BrakePressureBar": 42.5, "AbsIntervention": "ACTIVE"},
            timestamp_s=1.010,
        ),
        db.encode_message(
            "J1939_THERMAL_MUX",
            {"MuxChannel": 0, "OilTempC": 106.0, "OilPressureKpa": 415.0},
            timestamp_s=1.020,
        ),
    ]
    candump_lines = [fr.to_candump_line("can0") for fr in frames]
    for line, fr in zip(candump_lines, frames):
        print(f"  {line}  (CRC-15=0x{compute_frame_crc15(fr):04X})")

    for ts, msg_name, signals in db.decode_candump_lines(candump_lines, decode_choices=True):
        print(f"  [{ts:.3f}s] {msg_name}: {signals}")

    print("\n=== 2. Virtual OBD-II ECU Diagnostic Session (Modes 01, 03, 04) ===")
    ecu = VirtualObdEcu(
        VehicleTelemetryState(
            engine_load_pct=68.0,
            coolant_temp_c=91.0,
            engine_rpm=5420.5,
            vehicle_speed_kph=124.0,
            maf_airflow_gps=58.4,
            throttle_pos_pct=72.0,
            control_module_voltage_v=14.1,
            dtcs=["P0300", "C0035"],
        )
    )
    client = ObdDiagnosticClient()

    sup_resp = ecu.handle_request(client.build_pid_request(0x00))
    assert sup_resp is not None
    supported = decode_supported_pid_bitmask(sup_resp.data[3:7], base_pid=0x00)
    print(f"  Supported PIDs [01-20]: {[f'0x{p:02X}' for p in supported]}")

    for pid in (0x0C, 0x0D, 0x05, 0x10, 0x42):
        resp = ecu.handle_request(client.build_pid_request(pid))
        assert resp is not None
        reading = client.decode_pid_response(resp)
        print(f"  PID 0x{reading.pid:02X} ({reading.name}): {reading.value:.2f} {reading.unit}")

    dtc_resp = ecu.handle_request(client.build_dtc_request(clear=False))
    assert dtc_resp is not None
    print(f"  Stored DTCs: {client.decode_dtc_response(dtc_resp)}")
    ecu.handle_request(client.build_dtc_request(clear=True))
    dtc_after = ecu.handle_request(client.build_dtc_request(clear=False))
    assert dtc_after is not None
    print(f"  DTCs after Mode 04 clear: {client.decode_dtc_response(dtc_after)}")

    print("\n=== 3. ISO-TP Multi-Frame Mode 09 VIN Transfer ===")
    vin_pdu = bytes([0x49, 0x02, 0x01]) + b"WBA3A5C55CF256891"
    iso_frames = segment_isotp_frames(vin_pdu, arbitration_id=OBD_ECU_RESP_ID)
    for fr in iso_frames:
        print(f"  {fr.to_candump_line('can0')}")
    recovered = reassemble_isotp_frames(iso_frames)
    print(f"  Reassembled VIN: {recovered[3:].decode('ascii')}")


if __name__ == "__main__":
    main()
