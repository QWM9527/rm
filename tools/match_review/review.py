"""Offline RMUL review. One exported CSV per round."""
import csv
import sys
from pathlib import Path

FIELDS = "remaining_s,red_score,blue_score,red_total_cp,blue_total_cp,infantry,heavy,sentry,result".split(",")


def validate_snapshot(row, n):
    if any(x and not (x.isascii() and x.isdecimal()) for x in row[:5]):
        raise ValueError(f"第 {n} 行时间和数值应为非负整数或留空")
    if not row[0] or row[-1] not in ("", "红胜", "蓝胜", "平局", "作废"):
        raise ValueError(f"第 {n} 行缺少时间或结算值无效")
    return int(row[0])


def report(stream):
    rows = csv.reader(stream, strict=True)
    if next(rows, None) != FIELDS:
        raise ValueError("表头不符，请参考 example.csv")
    previous = None
    lines = []
    for n, row in enumerate(rows, 2):
        if len(row) != len(FIELDS) or previous and previous[-1]:
            raise ValueError(f"第 {n} 行列数错误或已结算")
        seconds = validate_snapshot(row, n)
        if previous and seconds > int(previous[0]):
            raise ValueError(f"第 {n} 行倒计时回升，请检查局次或校时")
        if previous is None or row[5:8] != previous[5:8]:
            crew = "  ".join(f"{role}={name or '未填'}" for role, name in
                              zip(("步兵", "重装", "哨兵"), row[5:8]))
            lines.append("复盘负责人  " + crew)
        score_r, score_b, cp_r, cp_b = (x or "—" for x in row[1:5])
        lines.append(f"剩余 {seconds//60:02d}:{seconds%60:02d}  比分 {score_r}:{score_b}  累计控制度 {cp_r}:{cp_b}")
        previous = row
    if previous is None:
        raise ValueError("无记录")
    lines.append("裁判结算  " + (previous[-1] or "待确认"))
    return "\n".join(lines)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("python review.py example.csv")
    try:
        with Path(sys.argv[1]).open(encoding="utf-8-sig", newline="") as source:
            print(report(source))
    except (OSError, ValueError, csv.Error) as exc:
        sys.exit(str(exc))
