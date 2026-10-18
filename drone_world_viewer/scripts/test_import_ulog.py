import unittest
from import_ulog import clean

class CleanTests(unittest.TestCase):
    def test_missing_sensor_values_are_not_zero(self):
        self.assertIsNone(clean(float('nan')))
        self.assertIsNone(clean(float('inf')))
        self.assertEqual(clean(0.0), 0.0)

    def test_numpy_values_and_metadata(self):
        import numpy as np
        self.assertEqual(clean(np.uint64(123)), 123)
        self.assertIsNone(clean(np.float32('nan')))
        self.assertEqual(clean(b'firmware'), 'firmware')
