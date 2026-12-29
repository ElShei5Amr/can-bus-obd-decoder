"""Unit tests for SAE J1979 OBD-II PID codec, DTC handling, and virtual ECU."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from can_frame import CanFrame  # noqa: E402
from obd2_simulator import (  # noqa: E402
    OBD_ECU_RESP_ID,
    PID_REGISTRY,
    ObdDiagnosticClient,
    VehicleTelemetryState,
    VirtualObdEcu,
    decode_dtc,
    decode_supported_pid_bitmask,
    encode_dtc,
)


class TestObd2Simulator(unittest.TestCase):
    def setUp(self) -> None:
        self.state = VehicleTelemetryState(
            engine_load_pct=60.0,
            coolant_temp_c=92.0,
            engine_rpm=4250.25,
            vehicle_speed_kph=112.0,
            intake_air_temp_c=27.0,
            maf_airflow_gps=48.75,
            throttle_pos_pct=50.0,
            fuel_level_pct=75.0,
            control_module_voltage_v=13.85,
            dtcs=["P0300", "C0035"],
        )
        self.ecu = VirtualObdEcu(self.state)
        self.client = ObdDiagnosticClient()

    def test_all_mode01_pids_roundtrip_within_quantization_tolerance(self) -> None:
        for pid, defn in PID_REGISTRY.items():
            req = self.client.build_pid_request(pid, timestamp_s=0.5)
            resp = self.ecu.handle_request(req)
            self.assertIsNotNone(resp)
            assert resp is not None
            self.assertEqual(resp.arbitration_id, OBD_ECU_RESP_ID)
            reading = self.client.decode_pid_response(resp)
            self.assertEqual(reading.pid, pid)
            self.assertEqual(reading.name, defn.name)
            expected = float(getattr(self.state, defn.name))
            self.assertAlmostEqual(reading.value, expected, delta=0.6)

    def test_supported_pid_bitmask_advertising(self) -> None:
        resp_00 = self.ecu.handle_request(self.client.build_pid_request(0x00))
        assert resp_00 is not None
        pids_01_20 = decode_supported_pid_bitmask(resp_00.data[3:7], base_pid=0x00)
        self.assertIn(0x0C, pids_01_20)
        self.assertIn(0x0D, pids_01_20)
        self.assertIn(0x20, pids_01_20)

        resp_20 = self.ecu.handle_request(self.client.build_pid_request(0x20))
        assert resp_20 is not None
        pids_21_40 = decode_supported_pid_bitmask(resp_20.data[3:7], base_pid=0x20)
        self.assertIn(0x2F, pids_21_40)
        self.assertIn(0x40, pids_21_40)

    def test_dtc_encode_decode_and_clear_workflow(self) -> None:
        for code in ("P0300", "P0171", "C0035", "B1200", "U0100"):
            raw = encode_dtc(code)
            self.assertEqual(decode_dtc(raw), code)

        resp = self.ecu.handle_request(self.client.build_dtc_request(clear=False))
        assert resp is not None
        self.assertEqual(self.client.decode_dtc_response(resp), ["P0300", "C0035"])

        clr_resp = self.ecu.handle_request(self.client.build_dtc_request(clear=True))
        assert clr_resp is not None
        self.assertEqual(clr_resp.data[1], 0x44)

        resp_after = self.ecu.handle_request(self.client.build_dtc_request(clear=False))
        assert resp_after is not None
        self.assertEqual(self.client.decode_dtc_response(resp_after), [])

    def test_negative_response_for_unsupported_pid_and_service(self) -> None:
        bad_pid_resp = self.ecu.handle_request(self.client.build_pid_request(0x1F))
        assert bad_pid_resp is not None
        with self.assertRaises(ValueError):
            self.client.decode_pid_response(bad_pid_resp)

        bad_svc = CanFrame(arbitration_id=0x7DF, data=b"\x01\x09\x55\x55\x55\x55\x55\x55")
        bad_svc_resp = self.ecu.handle_request(bad_svc)
        assert bad_svc_resp is not None
        self.assertEqual(bad_svc_resp.data[1:4], b"\x7F\x09\x11")


if __name__ == "__main__":
    unittest.main()
