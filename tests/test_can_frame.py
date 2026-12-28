"""Unit tests for CAN 2.0A/2.0B frame model, candump codec, DBC bit packing, and CRC-15."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from can_frame import (  # noqa: E402
    ByteOrder,
    CanFrame,
    compute_can_crc15_from_bits,
    compute_frame_crc15,
    decode_physical,
    encode_physical,
    extract_raw_bits,
    insert_raw_bits,
)


class TestCanFrame(unittest.TestCase):
    def test_standard_and_extended_id_validation(self) -> None:
        std = CanFrame(arbitration_id=0x7E8, data=b"\x04\x41\x0C\x1A\xF8")
        self.assertEqual(std.dlc, 5)
        self.assertFalse(std.is_extended_id)

        ext = CanFrame(arbitration_id=0x18FEF100, data=b"\x01\x02\x03\x04", is_extended_id=True)
        self.assertEqual(ext.dlc, 4)

        with self.assertRaises(ValueError):
            CanFrame(arbitration_id=0x800, data=b"\x00")
        with self.assertRaises(ValueError):
            CanFrame(arbitration_id=0x20000000, data=b"\x00", is_extended_id=True)
        with self.assertRaises(ValueError):
            CanFrame(arbitration_id=0x100, data=bytes(9))

    def test_candump_roundtrip_standard_and_extended(self) -> None:
        frame = CanFrame(
            arbitration_id=0x2F1,
            data=bytes.fromhex("1122334455667788"),
            timestamp_s=1700000000.125,
        )
        line = frame.to_candump_line("vcan0")
        iface, parsed = CanFrame.from_candump_line(line)
        self.assertEqual(iface, "vcan0")
        self.assertEqual(parsed, frame)

        iface2, ext_parsed = CanFrame.from_candump_line("(12.500000) can1 18FEF100#00FF12")
        self.assertEqual(iface2, "can1")
        self.assertTrue(ext_parsed.is_extended_id)
        self.assertEqual(ext_parsed.arbitration_id, 0x18FEF100)
        self.assertEqual(ext_parsed.data, bytes.fromhex("00FF12"))

    def test_intel_little_endian_pack_and_unpack_signed(self) -> None:
        buf = bytearray(8)
        # 12-bit signed steering angle at start_bit=4 (spans byte 0 upper nibble & byte 1)
        insert_raw_bits(buf, -325, start_bit=4, length=12, byte_order=ByteOrder.LITTLE_ENDIAN, is_signed=True)
        val = extract_raw_bits(bytes(buf), start_bit=4, length=12, byte_order=ByteOrder.LITTLE_ENDIAN, is_signed=True)
        self.assertEqual(val, -325)

    def test_motorola_big_endian_sawtooth_pack_and_unpack(self) -> None:
        # 16-bit engine RPM in big-endian DBC (@0): start_bit=7 (byte 0 MSB) -> byte0=0x1A, byte1=0xF8 -> 0x1AF8 = 6904
        payload = bytearray(8)
        insert_raw_bits(payload, 0x1AF8, start_bit=7, length=16, byte_order=ByteOrder.BIG_ENDIAN, is_signed=False)
        self.assertEqual(payload[0], 0x1A)
        self.assertEqual(payload[1], 0xF8)
        extracted = extract_raw_bits(bytes(payload), start_bit=7, length=16, byte_order=ByteOrder.BIG_ENDIAN)
        self.assertEqual(extracted, 0x1AF8)

        # Cross-nibble 12-bit Motorola signal starting at bit 3 (byte 0 bits 3..0 + byte 1 bits 7..0)
        buf2 = bytearray(8)
        insert_raw_bits(buf2, -120, start_bit=3, length=12, byte_order=ByteOrder.BIG_ENDIAN, is_signed=True)
        self.assertEqual(
            extract_raw_bits(bytes(buf2), start_bit=3, length=12, byte_order=ByteOrder.BIG_ENDIAN, is_signed=True),
            -120,
        )

    def test_physical_scaling_and_crc15_sensitivity(self) -> None:
        raw = encode_physical(value=1726.0, scale=0.25, offset=0.0, is_signed=False, length=16)
        self.assertEqual(raw, 6904)
        self.assertAlmostEqual(decode_physical(raw, scale=0.25, offset=0.0), 1726.0, places=9)

        f1 = CanFrame(arbitration_id=0x123, data=b"\xDE\xAD\xBE\xEF")
        f2 = CanFrame(arbitration_id=0x123, data=b"\xDE\xAD\xBE\xEE")
        crc1 = compute_frame_crc15(f1)
        crc2 = compute_frame_crc15(f2)
        self.assertTrue(0 <= crc1 <= 0x7FFF)
        self.assertNotEqual(crc1, crc2)

    def test_remote_frame_keeps_its_length(self) -> None:
        _, frame = CanFrame.from_candump_line("(1.000000) can0 123#R5")
        self.assertEqual(frame.dlc, 5)
        self.assertEqual(frame.to_candump_line(), "(1.000000) can0 123#R5")
        _, empty = CanFrame.from_candump_line("(1.000000) can0 123#R")
        self.assertNotEqual(compute_frame_crc15(frame), compute_frame_crc15(empty))

    def test_crc15_matches_the_published_check_value(self) -> None:
        # CRC-15/CAN check value for the ASCII string "123456789" is 0x059E.
        bits = [(byte >> s) & 1 for byte in b"123456789" for s in range(7, -1, -1)]
        self.assertEqual(compute_can_crc15_from_bits(bits), 0x059E)


if __name__ == "__main__":
    unittest.main()
