import csv
import io
import unittest
from pathlib import Path

from match import HEADER, replay, render


class MatchTest(unittest.TestCase):
    def setUp(self):
        with Path(__file__).with_name("round.csv").open(encoding="utf-8") as f:
            self.rows = list(csv.reader(f))[1:]

    def read(self, rows):
        stream = io.StringIO()
        csv.writer(stream).writerows([HEADER, *rows])
        stream.seek(0)
        return replay(stream)

    def test_sample(self):
        frames = self.read(self.rows)
        self.assertIn("哨兵负责人未填", frames[0]["alerts"])
        self.assertEqual(frames[4]["changes"], ["哨兵负责人 丙 → 丁"])
        self.assertEqual(frames[5]["phase"], "暂停中")
        self.assertEqual(frames[5]["branch"], "校时")
        self.assertEqual(frames[6]["phase"], "比赛中")
        self.assertEqual(frames[-1]["result"], "蓝胜")
        self.assertEqual(frames[-1]["score"], ["0", "1"])
        self.assertEqual(frames[-1]["cp"], ["20", "22"])

    def test_incomplete(self):
        f = self.read(self.rows[:8])[-1]
        self.assertEqual(f["phase"], "比赛中")
        self.assertEqual(f["result"], "")
        self.assertTrue(f["alerts"])

    def test_invalid_transitions(self):
        for rows in ([], self.rows[2:], self.rows[:3]+self.rows[6:],
                     self.rows+self.rows, self.rows[:5]+self.rows[4:]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                self.read(rows)

    def test_bad_inputs(self):
        for index, field, value in [(3, 2, "91"), (5, 1, ""), (6, 2, "61"),
                                    (9, 2, "1"), (9, -1, ""), (3, -1, "红胜"),
                                    (3, 3, "-1"), (9, -1, "未知"), (4, 0, "结束")]:
            rows = [r.copy() for r in self.rows]
            rows[index][field] = value
            with self.subTest(index=index, field=field), self.assertRaises(ValueError):
                self.read(rows)

    def test_short_round(self):
        rows = self.rows[:1]+self.rows[-2:]
        rows[-1][-1] = "作废"
        self.assertEqual(self.read(rows)[-1]["result"], "作废")

    def test_html(self):
        self.rows[0][1] = "<script>alert(1)</script>"
        self.rows[0][7] = "<img>"
        html = render(self.read(self.rows))
        self.assertNotIn("<script>", html)
        self.assertNotIn("<img>", html)
        self.assertEqual(html.count("<article "), len(self.rows))
        self.assertEqual(html, render(self.read(self.rows)))
