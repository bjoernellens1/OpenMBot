import struct
import unittest

from scripts import qemu_ota_smoke


class QemuOtaSmokeTests(unittest.TestCase):
    def test_guest_writer_source_parses(self):
        program = qemu_ota_smoke._PARTITIONS + qemu_ota_smoke._INSTALL
        compile(program, "guest-update", "exec")

    def test_reports_ota_states_for_the_correct_slots(self):
        flash = bytearray(b"\xff" * 0xF000)
        struct.pack_into("<I20xI", flash, 0xD000, 1, 2)
        self.assertTrue(qemu_ota_smoke.state_exists(flash, 0, 2))
        self.assertFalse(qemu_ota_smoke.state_exists(flash, 1, 0xFFFFFFFF))
        struct.pack_into("<I20xI", flash, 0xE000, 2, 4)
        self.assertTrue(qemu_ota_smoke.state_exists(flash, 1, 4))
        self.assertFalse(qemu_ota_smoke.state_exists(flash, 1, 2))
