import io
import unittest
from review import FIELDS, report


class TestReview(unittest.TestCase):
    def parse(self, data):
        return report(io.StringIO(",".join(FIELDS) + "\n" + data))

    def test_unknown(self):
        result = self.parse("0,0,1,0,,,,,")
        self.assertIn("比分 0:1", result)
        self.assertIn("累计控制度 0:—", result)
        self.assertIn("待确认", result)

    def test_pause_and_handoff(self):
        result = self.parse("65,,,,,,,甲,\n65,,,,,,,乙,红胜")
        self.assertEqual(result.count("01:05"), 2)
        self.assertIn("哨兵=乙", result)
        self.assertTrue(result.endswith("红胜"))

    def test_invalid(self):
        for data in ("", "1,2", "-1,,,,,,,,", "1,,,,,,,,\n2,,,,,,,,",
                     "1,,,,,,,,平局\n0,,,,,,,,", "0,,,,,,,,胜"):
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.parse(data)
