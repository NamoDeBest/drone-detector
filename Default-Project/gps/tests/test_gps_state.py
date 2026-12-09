import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from gps_state import GpsState, checksum_ok, coordinate, format_date  # noqa: E402


def sentence(body):
    checksum = 0
    for ch in body:
        checksum ^= ord(ch)
    return "$%s*%02X" % (body, checksum)


class NmeaTests(unittest.TestCase):
    def setUp(self):
        self.state = GpsState()

    def test_coordinate(self):
        self.assertAlmostEqual(coordinate("1345.1986", "N", True), 10.753310, places=6)
        self.assertAlmostEqual(coordinate("10030.1059", "E", False), 20.501765, places=6)
        self.assertAlmostEqual(coordinate("1345.1986", "S", True), -10.753310, places=6)
        self.assertIsNone(coordinate("bad", "N", True))

    def test_date(self):
        self.assertEqual(format_date("051226"), "2026-12-05")
        self.assertEqual(format_date("051299"), "1999-12-05")

    def test_checksum(self):
        line = sentence("GPGGA,103548,,,,,0,00,,,M,,M,,")
        self.assertTrue(checksum_ok(line))
        self.assertFalse(checksum_ok(line[:-1] + "0"))

    def test_no_fix(self):
        self.state.sentence(sentence("GPGGA,103548,,,,,0,00,,,M,,M,,"))
        snap = self.state.snapshot()
        self.assertEqual(snap["sentences"], 1)
        self.assertEqual(snap["valid"], 1)
        self.assertEqual(snap["bad"], 0)
        self.assertFalse(snap["fix"])
        self.assertIsNone(snap["lat"])

    def test_full_fix(self):
        self.state.sentence(sentence(
            "GPGGA,103549,1345.1986,N,10030.1059,E,1,08,0.9,12.4,M,0.0,M,,"
        ))
        self.state.sentence(sentence(
            "GPGSA,A,3,01,03,07,08,10,15,18,23,,,,,1.2,0.9,1.1"
        ))
        self.state.sentence(sentence(
            "GPGSV,2,1,08,01,42,061,45,03,15,118,33,07,68,312,48,08,33,205,38"
        ))
        self.state.sentence(sentence(
            "GPGSV,2,2,08,10,24,078,28,15,55,190,41,18,12,337,22,23,48,255,36"
        ))
        self.state.sentence(sentence(
            "GPRMC,103549,A,1345.1986,N,10030.1059,E,0.8,235.0,051226,,,A"
        ))

        snap = self.state.snapshot()
        self.assertTrue(snap["fix"])
        self.assertEqual(snap["fix_type"], 3)
        self.assertAlmostEqual(snap["lat"], 10.753310, places=6)
        self.assertAlmostEqual(snap["lon"], 20.501765, places=6)
        self.assertEqual(snap["sats_used"], 8)
        self.assertEqual(snap["sats_view"], 8)
        self.assertEqual(len(snap["satellites"]), 8)
        self.assertAlmostEqual(snap["speed_kmh"], 1.482, places=3)
        self.assertEqual(snap["course"], 235.0)
        self.assertEqual(snap["date"], "2026-12-05")
        self.assertEqual(snap["utc"], "10:35:49")
        self.assertTrue(any(sat["used"] for sat in snap["satellites"]))

    def test_bad_checksum(self):
        self.state.sentence("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00")
        snap = self.state.snapshot()
        self.assertEqual(snap["sentences"], 1)
        self.assertEqual(snap["bad"], 1)
        self.assertEqual(snap["valid"], 0)

    def test_log_download(self):
        self.state.sentence(sentence("GPGGA,103548,,,,,0,00,,,M,,M,,"))
        self.assertIn("$GPGGA", self.state.raw_log())
        self.assertTrue(self.state.raw_log().endswith("\n"))


if __name__ == "__main__":
    unittest.main()
