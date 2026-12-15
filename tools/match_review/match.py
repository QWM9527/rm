"""Round management and offline decision trace. No ROS dependencies."""
import argparse
import csv
import json
from html import escape
from pathlib import Path

from review import FIELDS, validate_snapshot

HEADER = ["event", "note", *FIELDS]
TRANSITIONS = {
    "未开始": {"准备": "准备中"},
    "准备中": {"检查": "准备中", "开始": "比赛中", "结束": "待结算"},
    "比赛中": {"记录": "比赛中", "暂停": "暂停中", "结束": "待结算"},
    "暂停中": {"记录": "暂停中", "恢复": "比赛中", "结束": "待结算"},
    "待结算": {"结算": "已结算"},
    "已结算": {},
}
ROLES = ("步兵", "重装", "哨兵")
BRANCHES = {
    "准备中": "核对复盘分工",
    "比赛中": "登记比赛快照",
    "暂停中": "保留暂停记录",
    "校时": "标记时间修正",
    "待结算": "等待裁判结果",
    "已结算": "归档并复盘",
}


def replay(stream):
    reader = csv.reader(stream, strict=True)
    if next(reader, None) != HEADER:
        raise ValueError("表头不符，请参考 round.csv")
    phase, previous, trace = "未开始", None, []
    for row in reader:
        n = reader.line_num

        def require(ok, reason):
            if not ok:
                raise ValueError(f"第 {n} 行 · {phase} · {reason}")

        require(len(row) == len(HEADER), "列数不符")
        event, note, *snapshot = [s.strip() for s in row]
        correction = event == "校时" and phase in ("比赛中", "暂停中")
        dest = phase if correction else TRANSITIONS[phase].get(event)
        require(dest, f"不允许事件「{event}」")
        require(not correction or note, "校时缺少依据")
        require(bool(snapshot[-1]) == (event == "结算"), "仅结算行必须填写结果")
        t = validate_snapshot(snapshot, n)
        changes = []
        if previous:
            old = previous["seconds"]
            if phase == "比赛中" and not correction:
                require(t <= old, "倒计时回升，请单列校时事件")
            if phase in ("暂停中", "待结算") and not correction:
                require(t == old, "暂停或待结算时计时应保持不变")
            if correction:
                changes.append(f"校时 {old} → {t} 秒")
            for role, before, after in zip(ROLES, previous["crew"], snapshot[5:8]):
                if before != after:
                    changes.append(f"{role}负责人 {before or '未填'} → {after or '未填'}")
        alerts = [role + "负责人未填" for role, name in zip(ROLES, snapshot[5:8]) if not name]
        if "" in snapshot[1:5]:
            alerts.append("比分或累计控制度缺项")
        if dest == "比赛中" and t == 0:
            alerts.append("时间为零，等待明确结束记录")
        branch = "校时" if correction else dest
        previous = dict(line=n, event=event, note=note, before=phase, phase=dest,
                        branch=branch, decision=BRANCHES[branch], seconds=t,
                        score=snapshot[1:3], cp=snapshot[3:5], crew=snapshot[5:8],
                        result=snapshot[-1], changes=changes, alerts=alerts)
        trace.append(previous)
        phase = dest
    if not trace:
        raise ValueError("无记录")
    return trace


def render(trace):
    def pair(values):
        return " ∶ ".join(v or "—" for v in values)

    controls, tabs, panels, rules = [], [], [], []
    for i, frame in enumerate(trace, 1):
        t = frame["seconds"]
        clock = f"{t//60:02d}:{t%60:02d}"
        controls.append(f'<input type="radio" name="step" id="s{i}" {"checked" if i==1 else ""}>')
        tabs.append(f'<label for="s{i}">{i:02d}　{escape(frame["event"])}　{clock}</label>')
        rules.append(f'#s{i}:checked~main #p{i}{{display:block}}'
                     f'#s{i}:checked~main label[for=s{i}]{{background:#12695f;color:white}}')
        tree = "".join(f'<li class="{"on" if k==frame["branch"] else ""}">{k} → {v}</li>'
                       for k, v in BRANCHES.items())
        crew = "　".join(f"{r} · {escape(v or '未填')}" for r, v in zip(ROLES, frame["crew"]))
        notes = "".join(f"<p>{escape(s)}</p>" for s in [*frame["changes"], frame["note"]] if s)
        warnings = "".join(f"<p class=warn>{s}</p>" for s in frame["alerts"])
        panels.append(f"""<article id="p{i}">
        <small>CSV 第 {frame['line']} 行　 /　{frame['before']} → {frame['event']} → {frame['phase']}</small>
        <h2>{frame['decision']}</h2>
        <div class="stats"><span>剩余时间<b>{clock}</b></span>
        <span>比分 · 红 / 蓝<b>{pair(frame['score'])}</b></span>
        <span>累计控制度 · 红 / 蓝<b>{pair(frame['cp'])}</b></span></div>
        <h3>比赛管理分支</h3><ul>{tree}</ul>
        <h3>复盘负责人</h3>{crew}{notes}{warnings}
        <footer>裁判结算　{frame['result'] or '待确认'}</footer></article>""")
    return ("""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1">
    <title>RMUL 2027 · 单局复盘</title><style>
    *{box-sizing:border-box}body{background:#eff4f6;color:#18314a;margin:4% auto;padding:0 18px;
    max-width:1080px;font:16px/1.6 system-ui,sans-serif}small,span{color:#51677d}
    main{display:grid;grid-template-columns:230px 1fr;gap:24px;margin-top:22px}
    input{position:absolute;opacity:0}label,li{display:block;padding:10px 14px;border-radius:9px}
    label{cursor:pointer;font-variant-numeric:tabular-nums}label:hover{background:#dae7ef}
    article,nav{background:white;border-radius:18px;padding:18px;align-self:start}
    nav{max-height:75vh;overflow:auto}article{display:none;padding:28px;overflow-wrap:anywhere}
    .stats,ul{display:grid;gap:10px;grid-template-columns:repeat(3,1fr);padding:0}
    ul{grid-template-columns:1fr 1fr}li,span{background:#f1f5f9}span{padding:12px;border-radius:10px}
    b{display:block;font-size:23px;color:#16334c}.on{background:#d6f6ed;color:#006357;font-weight:bold}
    .warn{color:#934705}footer{border-top:1px solid #ddd;padding-top:14px;margin-top:22px}
    @media(max-width:740px){main,ul,.stats{grid-template-columns:1fr}nav{max-height:170px}}
    """ + "".join(rules) + "</style><body><small>RMUL　/　2027　　3V3　·　离线记录</small>"
    + "<h1>单局管理与复盘</h1>选择事件，查看当时的判断与分工。绿色标出选中的分支。"
    + "".join(controls) + "<main><nav>" + "".join(tabs) + "</nav>"
    + "".join(panels) + "</main></body></html>")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("--html", type=Path)
    args = parser.parse_args()
    try:
        with args.csv_file.open(encoding="utf-8-sig", newline="") as stream:
            frames = replay(stream)
        if args.html:
            with args.html.open("x", encoding="utf-8") as output:
                output.write(render(frames))
        else:
            print(json.dumps(frames, ensure_ascii=False, indent=2))
    except (ValueError, OSError, csv.Error) as err:
        parser.error(str(err))
