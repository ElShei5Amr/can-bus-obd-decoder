"""Unit tests for the CAN/OBD-II CLI decoder and virtual ECU poll subcommands."""

import io
import json
import os
import sys
import tempfile
import unittest

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT_DIR, "src"))

from cli_decoder import decode_candump_to_records, main  # noqa: E402
from dbc_parser import parse_dbc  # noqa: E402


class TestCliDecoder(unittest.TestCase):
    def setUp(self) -> None:
        self.dbc_path = os.path.join(ROOT_DIR, "examples", "vehicle_powertrain.dbc")
        with open(self.dbc_path, "r", encoding="utf-8") as f:
            self.dbc_text = f.read()

    def test_decode_candump_to_records_includes_crc15_and_skips_comments(self) -> None:
        db = parse_dbc(self.dbc_text)
        f1 = db.encode_message(
            "ENGINE_STATUS",
            {"EngineRPM": 3500.0, "ThrottlePct": 40.0, "CoolantTempC": 88.0, "GearState": "SECOND", "TorqueNm": 120.0},
            timestamp_s=2.5,
        )
        records = decode_candump_to_records(
            self.dbc_text,
            ["# header comment", f1.to_candump_line("vcan0"), "(2.600000) vcan0 7DF#02010C0000000000"],
            decode_choices=True,
            include_crc15=True,
        )
        self.assertEqual(len(records), 1)
        rec = records[0]
        self.assertEqual(rec["message"], "ENGINE_STATUS")
        self.assertEqual(rec["channel"], "vcan0")
        self.assertTrue(str(rec["crc15"]).startswith("0x"))
        self.assertEqual(rec["signals"]["GearState"], "SECOND")  # type: ignore[index]

    def test_cli_decode_json_output_from_temp_log(self) -> None:
        db = parse_dbc(self.dbc_text)
        frame = db.encode_message(
            "STEERING_AND_BRAKE",
            {"SteeringAngleDeg": -12.5, "BrakePressureBar": 35.0, "AbsIntervention": "ACTIVE"},
            timestamp_s=4.25,
        )
        with tempfile.NamedTemporaryFile("w", suffix=".log", delete=False, encoding="utf-8") as tf:
            tf.write(frame.to_candump_line("can0") + "\n")
            log_path = tf.name

        try:
            buf = io.StringIO()
            rc = main(["decode", "--dbc", self.dbc_path, "--log", log_path, "--crc", "--format", "json"], stdout=buf)
            self.assertEqual(rc, 0)
            parsed = json.loads(buf.getvalue())
            self.assertEqual(len(parsed), 1)
            self.assertEqual(parsed[0]["message"], "STEERING_AND_BRAKE")
            self.assertEqual(parsed[0]["signals"]["AbsIntervention"], "ACTIVE")
        finally:
            os.remove(log_path)

    def test_cli_obd_poll_json_output(self) -> None:
        buf = io.StringIO()
        rc = main(
            ["obd-poll", "--pids", "0x0C,0x0D", "--rpm", "4800", "--speed", "118", "--dtcs", "P0300", "--format", "json"],
            stdout=buf,
        )
        self.assertEqual(rc, 0)
        payload = json.loads(buf.getvalue())
        self.assertEqual(len(payload["readings"]), 2)
        self.assertEqual(payload["readings"][0]["value"], 4800.0)
        self.assertEqual(payload["readings"][1]["value"], 118.0)
        self.assertEqual(payload["dtcs"], ["P0300"])
        self.assertEqual(payload["vin"], "WBA3A5C55CF256891")


if __name__ == "__main__":
    unittest.main()
