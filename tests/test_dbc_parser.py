"""Unit tests for Vector DBC parser and CAN signal encoder/decoder."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from can_frame import CanFrame  # noqa: E402
from dbc_parser import parse_dbc  # noqa: E402

SAMPLE_DBC = """
VERSION ""

BO_ 512 POWERTRAIN_STATUS: 8 ECU
 SG_ EngineRPM : 7|16@0+ (0.25,0) [0|16383.75] "rpm" DASH,TCU
 SG_ SteeringAngleDeg : 16|12@1- (0.1,0) [-204.8|204.7] "deg" EPS,ESC
 SG_ GearState : 28|4@1+ (1,0) [0|15] "" DASH

BO_ 2566844672 J1939_EEC1: 8 ECU
 SG_ DriverDemandPct : 8|8@1+ (1,-125) [-125|125] "%" VCU
 SG_ MuxMode M : 0|4@1+ (1,0) [0|15] "" LOGGER
 SG_ OilTempC m0 : 16|8@1+ (1,-40) [-40|215] "C" LOGGER
 SG_ BoostKpa m1 : 16|12@1+ (0.5,0) [0|2047.5] "kPa" LOGGER

VAL_ 512 GearState 0 "NEUTRAL" 1 "FIRST" 2 "SECOND" 7 "REVERSE" ;
"""


class TestDbcParser(unittest.TestCase):
    def setUp(self) -> None:
        self.db = parse_dbc(SAMPLE_DBC)

    def test_parses_standard_and_extended_dbc_messages(self) -> None:
        std_msg = self.db.get_by_id(0x200, is_extended_id=False)
        self.assertEqual(std_msg.name, "POWERTRAIN_STATUS")
        self.assertEqual(std_msg.dlc, 8)
        self.assertIn("EngineRPM", std_msg.signals)

        # 2566844672 = 0x80000000 | 0x18FEF100 (0x98FEF100)
        ext_msg = self.db.get_by_id(0x18FEF100, is_extended_id=True)
        self.assertEqual(ext_msg.name, "J1939_EEC1")
        self.assertTrue(ext_msg.is_extended_id)

    def test_encode_decode_mixed_endianness_signed_and_choices(self) -> None:
        frame = self.db.encode_message(
            "POWERTRAIN_STATUS",
            {"EngineRPM": 6420.5, "SteeringAngleDeg": -34.2, "GearState": "SECOND"},
            timestamp_s=1.25,
        )
        self.assertEqual(frame.arbitration_id, 0x200)
        msg_name, decoded = self.db.decode_frame(frame, decode_choices=True)
        self.assertEqual(msg_name, "POWERTRAIN_STATUS")
        self.assertAlmostEqual(float(decoded["EngineRPM"]), 6420.5, places=6)
        self.assertAlmostEqual(float(decoded["SteeringAngleDeg"]), -34.2, places=6)
        self.assertEqual(decoded["GearState"], "SECOND")

        _, raw_choice = self.db.decode_frame(frame, decode_choices=False)
        self.assertEqual(raw_choice["GearState"], 2.0)

    def test_multiplexed_extended_message_selects_active_branch(self) -> None:
        f0 = self.db.encode_message(
            "J1939_EEC1",
            {"MuxMode": 0, "DriverDemandPct": 42, "OilTempC": 98},
        )
        _, d0 = self.db.decode_frame(f0)
        self.assertEqual(d0["MuxMode"], 0.0)
        self.assertEqual(d0["DriverDemandPct"], 42.0)
        self.assertEqual(d0["OilTempC"], 98.0)
        self.assertNotIn("BoostKpa", d0)

        f1 = self.db.encode_message(
            "J1939_EEC1",
            {"MuxMode": 1, "DriverDemandPct": 85, "BoostKpa": 145.5},
        )
        _, d1 = self.db.decode_frame(f1)
        self.assertEqual(d1["MuxMode"], 1.0)
        self.assertEqual(d1["DriverDemandPct"], 85.0)
        self.assertAlmostEqual(float(d1["BoostKpa"]), 145.5, places=6)
        self.assertNotIn("OilTempC", d1)

    def test_decode_candump_stream_skips_unknown_and_remote_frames(self) -> None:
        f = self.db.encode_message(
            "POWERTRAIN_STATUS",
            {"EngineRPM": 3200.0, "SteeringAngleDeg": 12.5, "GearState": 1},
            timestamp_s=10.5,
        )
        lines = [
            f.to_candump_line("can0"),
            "(10.600000) can0 7DF#02010C0000000000",
            "(10.700000) can0 200#R4",
        ]
        stream = self.db.decode_candump_lines(lines, decode_choices=True)
        self.assertEqual(len(stream), 1)
        ts, name, signals = stream[0]
        self.assertAlmostEqual(ts, 10.5, places=6)
        self.assertEqual(name, "POWERTRAIN_STATUS")
        self.assertAlmostEqual(float(signals["EngineRPM"]), 3200.0, places=6)
        self.assertEqual(signals["GearState"], "FIRST")

    def test_invalid_mux_and_signal_outside_bo_raise_errors(self) -> None:
        with self.assertRaises(ValueError):
            parse_dbc('SG_ Orphan : 0|8@1+ (1,0) [0|255] "" ECU')
        with self.assertRaises(ValueError):
            self.db.encode_message(
                "J1939_EEC1", {"MuxMode": 0, "BoostKpa": 100.0}
            )


if __name__ == "__main__":
    unittest.main()
