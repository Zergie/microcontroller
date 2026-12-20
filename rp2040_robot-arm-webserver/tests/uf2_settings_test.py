import importlib.util
from pathlib import Path
import struct
import unittest

spec = importlib.util.spec_from_file_location('checker', Path(__file__).resolve().parents[1] / 'tools/check_uf2_settings.py')
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


def block(address):
    data = bytearray(512)
    struct.pack_into('<8I', data, 0, 0x0A324655, 0x9E5D5157, 0x2000, address, 256, 0, 1, 0xe48bff56)
    struct.pack_into('<I', data, 508, 0x0AB16F30)
    return data


class LayoutTests(unittest.TestCase):
    def test_application_only(self):
        checker.verify(block(checker.FLASH_BASE))
        checker.verify(block(checker.SETTINGS_START - 256))

    def test_protected_sector_and_overlap(self):
        for address in [checker.SETTINGS_START, checker.SETTINGS_START-128, checker.FLASH_BASE-256]:
            with self.assertRaises(ValueError):
                checker.verify(block(address))

    def test_malformed(self):
        for data in [b'', b'bad', bytes(512)]:
            with self.assertRaises(ValueError):
                checker.verify(data)


if __name__ == '__main__':
    unittest.main()
