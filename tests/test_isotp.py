"""Unit tests for ISO 15765-2 (ISO-TP) segmentation, reassembly, and flow control."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from can_frame import CanFrame  # noqa: E402
from isotp import (  # noqa: E402
    FlowControlConfig,
    FlowStatus,
    IsoTpReassembler,
    reassemble_isotp_frames,
    segment_isotp_frames,
)


class TestIsoTp(unittest.TestCase):
    def test_single_frame_roundtrip_and_padding(self) -> None:
        payload = b"\x41\x0C\x1A\xF8"
        frames = segment_isotp_frames(payload, arbitration_id=0x7E8, pad_byte=0x55)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].data, b"\x04\x41\x0C\x1A\xF8\x55\x55\x55")
        self.assertEqual(reassemble_isotp_frames(frames), payload)

    def test_obd2_mode09_vin_multiframe_roundtrip(self) -> None:
        # Mode 09 PID 02 response: [0x49, 0x02, 0x01] + 17-char VIN = 20 bytes
        vin_payload = bytes([0x49, 0x02, 0x01]) + b"1HGCM82633A004352"
        self.assertEqual(len(vin_payload), 20)

        frames = segment_isotp_frames(vin_payload, arbitration_id=0x7E8)
        # First Frame carries 6 bytes, remaining 14 bytes take 2 Consecutive Frames (7 + 7)
        self.assertEqual(len(frames), 3)
        self.assertEqual(frames[0].data[:2], b"\x10\x14")
        self.assertEqual(frames[1].data[0], 0x21)
        self.assertEqual(frames[2].data[0], 0x22)
        self.assertEqual(reassemble_isotp_frames(frames), vin_payload)

    def test_sequence_number_wraps_modulo_16_for_large_payload(self) -> None:
        # 130 bytes requires First Frame (6B) + 18 Consecutive Frames (wrapping SN 1..15, 0, 1, 2)
        payload = bytes((i * 7) & 0xFF for i in range(130))
        frames = segment_isotp_frames(payload, arbitration_id=0x7E8)
        self.assertEqual(len(frames), 19)
        sns = [f.data[0] & 0x0F for f in frames[1:]]
        self.assertEqual(sns[14], 0xF)
        self.assertEqual(sns[15], 0x0)
        self.assertEqual(sns[16], 0x1)
        self.assertEqual(reassemble_isotp_frames(frames), payload)

    def test_flow_control_frame_encode_decode(self) -> None:
        fc = FlowControlConfig(status=FlowStatus.CONTINUE_TO_SEND, block_size=8, st_min_ms=10)
        frame = fc.to_frame(arbitration_id=0x7E0)
        decoded = FlowControlConfig.from_frame(frame)
        self.assertEqual(decoded, fc)

        rx = IsoTpReassembler()
        payload = bytes(range(16))
        frames = segment_isotp_frames(payload, arbitration_id=0x7E8)
        self.assertIsNone(rx.feed(frames[0]))
        self.assertIsNone(rx.feed(frame))  # Flow control interleaved cleanly
        self.assertIsNone(rx.feed(frames[1]))
        self.assertEqual(rx.feed(frames[2]), payload)

    def test_sequence_mismatch_and_invalid_frames_raise_value_error(self) -> None:
        frames = segment_isotp_frames(b"ABCDEFGHIJKLMNOP", arbitration_id=0x7E8)
        bad_cf = CanFrame(arbitration_id=0x7E8, data=bytes([0x22]) + frames[1].data[1:])
        rx = IsoTpReassembler()
        rx.feed(frames[0])
        with self.assertRaises(ValueError):
            rx.feed(bad_cf)
        self.assertFalse(rx.in_progress)

        with self.assertRaises(ValueError):
            segment_isotp_frames(b"", arbitration_id=0x7E8)


if __name__ == "__main__":
    unittest.main()
