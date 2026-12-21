import unittest
from monitor import parse


class Parsing(unittest.TestCase):
    def setUp(self):
        self.valid = b'T1,100,10,1,0,10,0.12,0.500,0.00,0.06,0.00,0.00,2.8500,0.000,0.000,0.000,0,1,2,0,0,2875,0,0,0,15,255\r\n'

    def test_units_and_fields(self):
        row = parse(self.valid)
        self.assertEqual(row['mcu_ms'], 100)
        self.assertEqual(row['motor_rad'], 2.85)
        self.assertEqual(row['valid_bits'], 15)
        self.assertEqual(row['zero_raw'], 2875)

    def test_corruption_and_old_protocol_rejected(self):
        for raw in (self.valid[:80], b'CENTER fault=NONE', self.valid.replace(b'0.12', b'nan'),
                    self.valid.replace(b'T1', b'T2'), self.valid.replace(b',15,255', b',16,255'), b'\xff'):
            with self.assertRaises((ValueError, UnicodeError)):
                parse(raw)


if __name__ == '__main__':
    unittest.main()
