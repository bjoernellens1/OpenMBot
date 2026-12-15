import re
import unittest
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "firmware" / "core"


class FirmwareLayoutTest(unittest.TestCase):
    def test_cmake_sources_exist(self):
        text = (CORE / "micropython.cmake").read_text()
        sources = re.findall(r"\$\{CMAKE_CURRENT_LIST_DIR\}/([\w/]+\.c)\b", text)
        self.assertIn("drivers/mbuild.c", sources)
        for source in sources:
            self.assertTrue((CORE / source).is_file(), source)

    def test_drivers_on_include_path(self):
        text = (CORE / "micropython.cmake").read_text()
        self.assertIn("${CMAKE_CURRENT_LIST_DIR}/drivers", text)
        self.assertFalse((CORE / "mbuild.c").exists())
        self.assertTrue((CORE / "drivers" / "mbuild.h").is_file())

    def test_wifi_patch_keeps_usb_only_fallback(self):
        text = (CORE / "micropython-v1.29.0-wifi-link.patch").read_text()
        self.assertIn('if("$ENV{OPENMBOT_CONNECTED}" STREQUAL "1")', text)
        self.assertIn('if("$ENV{OPENMBOT_USB_ONLY}" STREQUAL "1")', text)
        self.assertIn("OPENMBOT_USB_ONLY conflicts with", text)


if __name__ == "__main__":
    unittest.main()
