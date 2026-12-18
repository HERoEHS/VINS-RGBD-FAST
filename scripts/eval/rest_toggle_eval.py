#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 쉬기 저속 유지(v0.5) 무작위 시험 분석기(ROS 불필요): 노드 로그·주입 csv·TUM·/proc 표본 csv → C1~C9 판정·보고서.
# 사용: rest_toggle_eval.py --log <log> --inject <csv> --tum <tum> --proc <csv>
#       [--stationary] [--bag-duration <s>] [--report <md>]
# 모든 시각 비교는 벽시계 epoch(로그 머리 시각·주입 csv). TUM 은 센서 시각이라 C6(과 C1 끝 확인)에만 쓴다.
# 기대 사건은 rest_slow.h 의 RestDecider 를 그대로 옮긴 파이썬판을 0.2 s 격자로 돌려 만든다.
# v0.5 로그: "[REST-SLOW] 저속 시작 ..." / "[REST-SLOW] 저속 끝 쉰 ... 까닭=..." — 재초기화 없음.

import argparse
import math
import os
import re
import statistics
import sys
from dataclasses import dataclass

WAKE_TOL_S = 0.5
# 노드의 0.2 s 판단 타이머와 분석기의 0.2 s 격자는 박자(위상)가 달라, 실제 사건이 기대보다 최대 한 칸 먼저 올 수 있다.
TICK_TOL_S = 0.25
DAWN_DEADLOCK_S = 15.0
STALE_S = 2.0
HOLD_S = 2.0
# 해가 선 뒤 저속을 미루는 시간(노드 rest_slow_init_grace_s 기본) — 노드 로그 'REST_SLOW:' 줄 값이 있으면 그것을 쓴다
GRACE_S = 5.0
GRID_S = 0.2


class RestDecider:
    """rest_slow.h RestDecider 그대로."""

    def __init__(self, stale_s=STALE_S, hold_s=HOLD_S):
        self.stale_s = stale_s
        self.hold_s = hold_s
        self.holding = False
        self.hold_start_s = 0.0
        self.want = False
        self.exit_awake = False

    def update(self, now_s, last_is_rest, has_last_recv, last_recv_s):
        signal_ok = bool(last_is_rest and has_last_recv and
                         (now_s - last_recv_s) <= self.stale_s)
        if not signal_ok:
            self.exit_awake = (not last_is_rest) and has_last_recv
            self.holding = False
            self.want = False
            return False
        if not self.holding:
            self.holding = True
            self.hold_start_s = now_s
        if now_s - self.hold_start_s >= self.hold_s:
            self.want = True
        return self.want

    def reset(self):
        self.holding = False
        self.hold_start_s = 0.0
        self.want = False
        self.exit_awake = False


RestPauseDecider = RestDecider  # v0.4 이름 호환


@dataclass
class Check:
    key: str
    verdict: str  # PASS | FAIL | INFO
    summary: str


def parse_inject(path):
    """주입 csv → (publishes[(t, kind, data)], segments[(t0, kind, planned)])."""
    publishes = []
    segments = []
    if not path or not os.path.exists(path):
        return publishes, segments
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            try:
                t = float(parts[0])
            except (ValueError, IndexError):
                continue
            if len(parts) >= 4 and parts[1] == "segment":
                try:
                    planned = float(parts[3])
                except ValueError:
                    continue
                segments.append((t, parts[2], planned))
            elif len(parts) >= 3 and parts[1] in ("rest", "awake", "unknown"):
                data = parts[2] if len(parts) > 2 else ""
                publishes.append((t, parts[1], data))
            elif len(parts) >= 2 and parts[1] == "silence_start":
                continue
    publishes.sort(key=lambda x: x[0])
    segments.sort(key=lambda x: x[0])
    return publishes, segments


def parse_lift_periods(path):
    """주입 csv 의 들림 줄 → [{start, end, D, lifted, grounded}]. 들림 줄이 없으면 []."""
    if not path or not os.path.exists(path):
        return []
    lift_msgs = []
    lift_segments = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) < 2:
                continue
            try:
                t = float(parts[0])
            except ValueError:
                continue
            if parts[1] == "lift" and len(parts) >= 3:
                lift_msgs.append((t, parts[2]))
            elif len(parts) >= 4 and parts[1] == "segment" and parts[2] == "lift":
                try:
                    lift_segments.append((t, float(parts[3])))
                except ValueError:
                    pass
    lift_msgs.sort(key=lambda x: x[0])
    periods = []
    cur = None
    for t, state in lift_msgs:
        if state == "LIFTED":
            if cur is None:
                cur = {"lifted": [], "grounded": [], "start": t}
            cur["lifted"].append(t)
        elif state == "GROUNDED" and cur is not None:
            cur["grounded"].append(t)
            cur["end"] = cur["lifted"][-1]
            periods.append(cur)
            cur = None
    if cur is not None:
        cur["end"] = cur["lifted"][-1]
        periods.append(cur)
    out = []
    for p0 in periods:
        D = None
        if lift_segments:
            st, dd = min(lift_segments, key=lambda x: abs(x[0] - p0["start"]))
            if abs(st - p0["start"]) <= 2.5:
                D = dd
        if D is None:
            D = max(1.0, p0["end"] - p0["start"] + 1.0)
        p0["D"] = D
        out.append(p0)
    return out


def simulate_expected(publishes, segments=None, grid_s=GRID_S, stale_s=STALE_S, hold_s=HOLD_S):
    """0.2 s 격자로 decider 를 돌려 want 오름/내림과 참 구간을 만든다."""
    if not publishes:
        return [], [], [], []
    t0 = publishes[0][0]
    last_end = publishes[-1][0]
    if segments:
        last_end = max(last_end, segments[-1][0] + segments[-1][2])
    end_t = last_end + 0.5

    decider = RestDecider(stale_s=stale_s, hold_s=hold_s)
    last_is_rest = False
    has = False
    last_recv = 0.0
    idx = 0
    rises = []
    falls = []  # (t, reason)
    intervals = []
    prev_want = False
    rise_t = None

    k = 0
    while True:
        t = t0 + grid_s * k
        if t > end_t + 1e-9:
            break
        while idx < len(publishes) and publishes[idx][0] <= t + 1e-9:
            pt, kind, data = publishes[idx]
            last_is_rest = (kind == "rest") or (data == "rest")
            has = True
            last_recv = pt
            idx += 1
        want = decider.update(t, last_is_rest, has, last_recv)
        if want and not prev_want:
            rises.append(t)
            rise_t = t
        elif (not want) and prev_want:
            falls.append((t, "awake" if decider.exit_awake else "stale"))
            if rise_t is not None:
                intervals.append((rise_t, t))
            rise_t = None
        prev_want = want
        k += 1
    if prev_want and rise_t is not None:
        intervals.append((rise_t, end_t))
    return rises, falls, intervals, [p[0] for p in publishes]


LOG_TS_RE = re.compile(r"\[(?:INFO|WARN|ERROR|DEBUG|FATAL)\]\s*\[([0-9]+(?:\.[0-9]+)?)\]")  # 줄 머리에 잘린 "position: …" 출력이 붙을 수 있어 줄 어디서든 찾는다


REST_SLOW_CFG_RE = re.compile(
    r"REST_SLOW: (\S+) topic=\S+ stale=([0-9.]+)s hold=([0-9.]+)s hz=([0-9.]+) grace=([0-9.]+)s")


# 해(NON_LINEAR)를 내리는 노드 경로 셋 — 모두 clearState 뒤 해 거울을 끄고, 다시 서면 유예부터 센다(critic: 셋 다 구간을 끊어야 함)
#   "system reboot!"(estimator 실패 감지) · "[GAP-RESET] restart the estimator …"(영상 끊김) · "restart the estimator!"(재설정 요청)
RESET_MARKS = ("system reboot", "restart the estimator")


def parse_log(path):
    events = {
        "pauses": [],
        "resumes": [],  # (t, 까닭)
        "dawns": [],    # (t, 깸→해 값)
        "init_ends": [],
        "rejects": [],
        "log_end": None,
        "crash_markers": 0,
        "reboot_non_rest": 0,
        "system_reboot": 0,
        "reboot_ts": [],   # 해가 내려간 시각(failure detection 재부팅) — 해가 선 구간의 끝
        "cfg": None,       # 노드 시작 줄 'REST_SLOW: 켬 … stale= hold= hz= grace=' 의 값(없으면 None)
        "lines": 0,        # 시각이 붙은 로그 줄 수(0 이면 로그가 비었음)
    }
    if not path or not os.path.exists(path):
        return events
    crash_re = re.compile(r"Segmentation fault|SIGSEGV|Assertion|terminate called|core dumped")
    with open(path, encoding="utf-8", errors="replace") as f:
        # VINS 의 터미널 위치 출력("position: x, y, z\r", 줄바꿈 없음, 다른 스레드)이 로그 줄 한가운데에 끼어든다
        #   ("[vins_esti" + 위치 출력 + "mator]: …") — 끼어든 조각을 지워 원래 줄을 되살린다.
        pos_re = re.compile(r"position: [-+0-9.eE, ]*\r")
        for line in (pos_re.sub("", raw) for raw in f):
            events["crash_markers"] += len(crash_re.findall(line))
            if "[REBOOT-SEED]" in line and "까닭=rest" not in line:
                events["reboot_non_rest"] += 1
            if "system reboot" in line:
                events["system_reboot"] += 1
            m = LOG_TS_RE.search(line)
            if not m:
                continue
            t = float(m.group(1))
            events["lines"] += 1
            cm = REST_SLOW_CFG_RE.search(line)
            if cm and events["cfg"] is None:
                events["cfg"] = {"enabled": cm.group(1).startswith("켬"), "stale": float(cm.group(2)),
                                 "hold": float(cm.group(3)), "hz": float(cm.group(4)),
                                 "grace": float(cm.group(5))}
            if events["log_end"] is None or t > events["log_end"]:
                events["log_end"] = t
            if any(k in line for k in RESET_MARKS):
                events["reboot_ts"].append(t)
            if "[REST-SLOW] 저속 시작" in line:
                events["pauses"].append(t)
            elif "[REST-SLOW] 저속 끝" in line:
                rm = re.search(r"까닭=(awake|stale|reinit)", line)
                events["resumes"].append((t, rm.group(1) if rm else "?"))
            elif "[INIT-DIAG] init끝" in line:
                events["init_ends"].append(t)
    events["pauses"].sort()
    events["resumes"].sort(key=lambda x: x[0])
    events["dawns"].sort(key=lambda x: x[0])
    events["init_ends"].sort()
    if events["log_end"] is None:
        all_t = (events["pauses"] + [r[0] for r in events["resumes"]] +
                 [d[0] for d in events["dawns"]] + events["init_ends"])
        events["log_end"] = max(all_t) if all_t else 0.0
    return events


def nonlinear_intervals(init_ends, pauses, log_end, reboots=()):
    ivs = []
    # v0.5 는 쉬는 동안 해를 내리지 않는다(재초기화 없음) — 해가 선 구간은 다음 VINS 자체 재부팅에서만 끝난다.
    ends = sorted(list(reboots))
    for t_i in init_ends:
        end = None
        for p in ends:
            if p > t_i:
                end = p
                break
        if end is None:
            end = log_end
        if end > t_i:
            ivs.append((t_i, end))
    ivs.sort()
    merged = []
    for s, e in ivs:
        if merged and s <= merged[-1][1] + 1e-9:
            merged[-1] = (merged[-1][0], max(merged[-1][1], e))
        else:
            merged.append((s, e))
    return merged


def expected_pauses(want_intervals, nl_intervals, reboots=(), grace_s=GRACE_S):
    out = []
    for rise, fall in want_intervals:
        # 한 rest 구간 안에서 VINS 가 스스로 재부팅해 해가 다시 서면(까닭=reinit 뒤) 저속에 다시 들어간다 —
        #   해가 선 구간마다 하나씩 기대한다(#19 재리뷰 P2: 재초기화 중 rest 유지).
        for s, e in nl_intervals:
            # 노드는 해가 선 뒤 grace_s 동안은 쉬는 중이어도 평소 주기 — 이미 rest 인 채로 (재)초기화가 끝나면 s+grace 에 들어간다
            cand = max(rise, s + grace_s)
            # 해가 선 구간은 실제 멈춤에서 끝나는데, 그 멈춤이 격자 박자 차이로 기대보다 먼저 올 수 있다 — 한 칸 여유
            # 그 순간 바로 뒤 VINS 자체 재부팅이 나면 트래커가 잠금을 얻을 때 이미 INITIAL 이라 거부된다 → 다음 구간으로
            if any(cand - TICK_TOL_S <= rb <= cand + WAKE_TOL_S for rb in reboots):
                continue
            if cand < min(fall, e + TICK_TOL_S) - 1e-9:
                out.append(cand)
    out.sort()
    return out


def parse_tum(path):
    rows = []
    if not path or not os.path.exists(path):
        return rows
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split()
            if len(p) < 8:
                continue
            try:
                rows.append([float(x) for x in p[:8]])
            except ValueError:
                continue
    return rows


def yaw_deg(qx, qy, qz, qw):
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(yaw)


def wrap_deg(d):
    return abs(((d + 180.0) % 360.0) - 180.0)


def parse_proc(path):
    rows = []
    if not path or not os.path.exists(path):
        return rows
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("wall_s"):
                continue
            p = line.split(",")
            if len(p) < 3:
                continue
            try:
                rows.append((float(p[0]), float(p[1]), float(p[2])))
            except ValueError:
                continue
    rows.sort(key=lambda x: x[0])
    return rows


def percentile_nearest(values, p):
    if not values:
        return None
    s = sorted(values)
    idx = int(math.ceil(p * len(s))) - 1
    idx = max(0, min(len(s) - 1, idx))
    return s[idx]


def linear_slope(xs, ys):
    n = len(xs)
    if n < 2:
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    var = sum((x - mx) ** 2 for x in xs)
    if var <= 0.0:
        return None
    cov = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    return cov / var


def analyze(log_path, inject_path, tum_path, proc_path, stationary=False,
            bag_duration=None, bag_end=None, lift_hold_max=60.0):
    publishes, segments = parse_inject(inject_path)
    ev = parse_log(log_path)
    cfg = ev["cfg"] or {"stale": STALE_S, "hold": HOLD_S, "grace": GRACE_S}
    rises, falls, want_intervals, pub_times = simulate_expected(
        publishes, segments, stale_s=cfg["stale"], hold_s=cfg["hold"])
    nl_ivs = nonlinear_intervals(ev["init_ends"], ev["pauses"], ev["log_end"], ev["reboot_ts"])
    exp_pauses = expected_pauses(want_intervals, nl_ivs, ev["reboot_ts"], grace_s=cfg["grace"])
    pauses = ev["pauses"]
    resumes = ev["resumes"]
    dawns = ev["dawns"]
    tum = parse_tum(tum_path)
    proc = parse_proc(proc_path)

    checks = {}

    # ── C1 교착 0 (v0.5: 재초기화 없음 → crash·TUM 끝만 본다) ────────────────
    c1_problems = []
    if ev["lines"] == 0:  # 로그가 비면 모든 기대가 사라져 PASS 로 새므로 먼저 막는다(#19 재리뷰 P2)
        c1_problems.append("노드 로그 비어 있음")
    if ev["crash_markers"] != 0:
        c1_problems.append(f"crash 표지 {ev['crash_markers']}개")
    tum_note = ""
    # bag 끝(센서 시각)은 metadata 의 시작+길이로 받는 게 맞다 — TUM 첫 줄은 초기화가 끝난 뒤라
    #   "TUM 첫 시각 + 길이" 는 초기화 시간만큼 늦게 잡혀 거짓 FAIL 을 낸다(bag_end 없을 때만 대신 씀).
    if not tum:  # 길이 옵션이 없어도 VINS 출력이 0줄이면 시험이 안 돈 것(critic: 빈 입력이 PASS 로 새지 않게)
        c1_problems.append("TUM 비어 있음")
    elif (bag_end is not None) or (bag_duration is not None and bag_duration > 0):
        tum_first, tum_last = tum[0][0], tum[-1][0]
        if bag_end is None:
            bag_end = tum_first + bag_duration
        diff = tum_last - bag_end
        if abs(diff) > 3.0:
            c1_problems.append(
                f"TUM 마지막 {tum_last:.2f} 이 bag 끝 {bag_end:.2f} 에서 {diff:+.2f}s")
        tum_note = f", TUM끝-bag끝={diff:+.2f}s"
    checks["C1"] = Check(
        "C1", "PASS" if not c1_problems else "FAIL",
        ("교착·crash 0(v0.5 재초기화 없음)" + tum_note)
        if not c1_problems else "; ".join(c1_problems))

    # ── C2 깜빡임 ────────────────────────────────────────────────────────────
    blink_fail = []
    blink_checked = 0
    for seg_t0, kind, planned in segments:
        if kind != "rest":
            continue
        seg_t1 = seg_t0 + planned
        overlaps = any(not (wf <= seg_t0 + 1e-9 or wr >= seg_t1 - 1e-9)
                       for wr, wf in want_intervals)
        if overlaps:
            continue
        blink_checked += 1
        inside = [p for p in pauses if seg_t0 - 1e-6 <= p < seg_t1]
        if inside:
            blink_fail.append(
                f"짧은 rest [{seg_t0:.2f},{seg_t1:.2f}) 안 저속 시작 {len(inside)}개")
    checks["C2"] = Check(
        "C2", "PASS" if not blink_fail else "FAIL",
        (f"want 참 안 된 rest {blink_checked}구간에 저속 시작 0")
        if not blink_fail else "; ".join(blink_fail[:5]))

    # ── C3 저속 시작 맞춤(v0.5: 시드 재시도 없음) ─────────────────────────────
    c3_problems = []
    if want_intervals and not nl_ivs:
        # rest 는 쐈는데 해가 선 기록(init끝)이 없으면 기대 저속 진입 자체를 셀 수 없다 — 통과로 두지 않는다(#19 재리뷰 P2)
        c3_problems.append(f"want 참 {len(want_intervals)}구간인데 init끝 기록 0 — 기대 저속 진입을 셀 수 없음")
    for e in exp_pauses:
        hits = [p for p in pauses if e - TICK_TOL_S <= p <= e + WAKE_TOL_S + 1e-6]
        if len(hits) != 1:
            c3_problems.append(f"기대 {e:.2f} 창에 저속 시작 {len(hits)}개")
    unmatched = []
    for p in pauses:
        if not any(e - TICK_TOL_S <= p <= e + WAKE_TOL_S + 1e-6 for e in exp_pauses):
            unmatched.append(p)
    if unmatched:
        c3_problems.append("기대 없는 저속 시작 " + ",".join(f"{p:.2f}" for p in unmatched[:5]))
    checks["C3"] = Check(
        "C3", "PASS" if not c3_problems else "FAIL",
        f"기대 저속 시작 {len(exp_pauses)}개, 실제 {len(pauses)}개 일치"
        if not c3_problems else "; ".join(c3_problems[:6]))

    # ── C4 저속 끝 맞춤 ──────────────────────────────────────────────────────
    c4_problems = []
    c4_checked = 0
    for p in pauses:
        fall = None
        for f, why in falls:
            if f > p - 1e-9:
                fall = (f, why)
                break
        if fall is None:
            continue
        c4_checked += 1
        f, exp_why = fall
        hits = [(rt, rw) for rt, rw in resumes if f - TICK_TOL_S <= rt <= f + WAKE_TOL_S + 1e-6]
        if not hits:
            c4_problems.append(f"내림 {f:.2f} 창에 저속 끝 없음")
        elif not any(rw == exp_why for _, rw in hits):
            got = ",".join(rw for _, rw in hits)
            c4_problems.append(f"내림 {f:.2f} 까닭 기대={exp_why} 실제={got}")
    checks["C4"] = Check(
        "C4", "PASS" if not c4_problems else "FAIL",
        f"저속 시작 뒤 내림 {c4_checked}개 저속 끝 시각·까닭 일치"
        if not c4_problems else "; ".join(c4_problems[:6]))

    # ── C5 깸→해 (v0.5 전용 아님) ────────────────────────────────────────────
    checks["C5"] = Check("C5", "INFO", "v0.5 에서는 재초기화 없음")

    # ── C6 좌표 이어짐 ────────────────────────────────────────────────────────
    gaps = []
    for i in range(len(tum) - 1):
        dt = tum[i + 1][0] - tum[i][0]
        if dt > 1.5:
            a, b = tum[i], tum[i + 1]
            dpos = math.sqrt((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2 + (b[3] - a[3]) ** 2)
            y1 = yaw_deg(a[4], a[5], a[6], a[7])
            y2 = yaw_deg(b[4], b[5], b[6], b[7])
            dyaw = wrap_deg(y2 - y1)
            gaps.append((a[0], b[0], dt, dpos, dyaw))
    # 연속 두 줄 사이 위치 차 최대 — 1 Hz 출력에서도 이어짐을 직접 본다.
    consec_max_pos = 0.0
    consec_pair = None
    for i in range(len(tum) - 1):
        a, b = tum[i], tum[i + 1]
        dpos = math.sqrt((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2 + (b[3] - a[3]) ** 2)
        if dpos > consec_max_pos:
            consec_max_pos = dpos
            consec_pair = (a[0], b[0])
    if gaps:
        max_pos = max(g[3] for g in gaps)
        max_yaw = max(g[4] for g in gaps)
        c6_sum = (f"틈(>1.5s) {len(gaps)}개(저속 시작 {len(pauses)}개), "
                  f"최대 위치차 {max_pos:.3f}m·yaw차 {max_yaw:.2f}°, "
                  f"연속 두 줄 최대 위치차 {consec_max_pos:.3f}m")
        if stationary:
            ok_gap = all(g[3] < 0.05 and g[4] < 1.0 for g in gaps)
            ok_consec = consec_max_pos < 0.05
            c6_v = "PASS" if (ok_gap and ok_consec) else "FAIL"
            if not ok_gap:
                bad = [g for g in gaps if not (g[3] < 0.05 and g[4] < 1.0)]
                c6_sum += f" — 틈 기준 넘음 {len(bad)}개(첫 {bad[0][0]:.2f}: " \
                          f"{bad[0][3]:.3f}m/{bad[0][4]:.2f}°)"
            if not ok_consec:
                c6_sum += f" — 연속 줄 기준 넘음(첫 {consec_pair[0]:.2f}: {consec_max_pos:.3f}m)"
        else:
            c6_v = "INFO"
    else:
        c6_sum = (f"틈(>1.5s) 없음(저속 시작 {len(pauses)}개), "
                  f"연속 두 줄 최대 위치차 {consec_max_pos:.3f}m")
        if stationary and consec_max_pos >= 0.05:
            c6_v = "FAIL"
            c6_sum += f" — 연속 줄 기준 넘음(첫 {consec_pair[0]:.2f}: {consec_max_pos:.3f}m)"
        else:
            c6_v = "PASS" if stationary else "INFO"
    checks["C6"] = Check("C6", c6_v, c6_sum)

    # ── C7 메모리 ─────────────────────────────────────────────────────────────
    if proc:
        t_first = proc[0][0]
        rss_first = proc[0][1]
        rss_max = max(r[1] for r in proc)
        rss_last = proc[-1][1]
        later = [r for r in proc if r[0] >= t_first + 60.0]
        xs = [(r[0] - t_first) / 60.0 for r in later]
        ys = [r[1] / 1024.0 for r in later]
        slope = linear_slope(xs, ys)
        if slope is None:
            c7_v = "INFO"
            c7_sum = (f"처음={rss_first/1024:.1f}MB 최대={rss_max/1024:.1f}MB "
                      f"끝={rss_last/1024:.1f}MB 기울기=표본 부족(60s 뒤 {len(later)}점)")
        else:
            c7_v = "PASS" if slope < 1.0 else "FAIL"
            c7_sum = (f"처음={rss_first/1024:.1f}MB 최대={rss_max/1024:.1f}MB "
                      f"끝={rss_last/1024:.1f}MB 기울기={slope:+.2f}MB/분")
            # 쉬는 시간 비율 — 깨어 있는 동안은 평소에도 늘어난다(스위치 끈 기준 재생 약 +9 MB/분)
            paused_s = 0.0
            for p0 in pauses:
                nxt = [r for r, _ in resumes if r > p0]
                paused_s += ((nxt[0] if nxt else proc[-1][0]) - p0)
            span = max(proc[-1][0] - t_first, 1e-6)
            if c7_v == "FAIL" and paused_s / span < 0.5:
                c7_v = "INFO"
                c7_sum += f" — 쉰 시간 {100*paused_s/span:.0f}% 뿐이라 평소 증가가 섞임(판정 안 함)"
    else:
        c7_v, c7_sum = "INFO", "표본 없음"
    checks["C7"] = Check("C7", c7_v, c7_sum)

    # ── C8 CPU ────────────────────────────────────────────────────────────────
    sleep_windows = []
    for p in pauses:
        rr = None
        for rt, _ in resumes:
            if rt > p:
                rr = rt
                break
        if rr is not None and rr > p + 1.0:
            sleep_windows.append((p + 1.0, rr))
    if len(proc) >= 2 and sleep_windows:
        try:
            clk = os.sysconf("SC_CLK_TCK")
        except (ValueError, OSError):
            clk = 100
        sl_cpu = sl_wall = 0.0
        ot_cpu = ot_wall = 0.0
        for i in range(len(proc) - 1):
            t1, _, tk1 = proc[i]
            t2, _, tk2 = proc[i + 1]
            dw = t2 - t1
            if dw <= 0.0:
                continue
            dc = (tk2 - tk1) / float(clk)
            mid = 0.5 * (t1 + t2)
            if any(a <= mid <= b for a, b in sleep_windows):
                sl_cpu += dc
                sl_wall += dw
            else:
                ot_cpu += dc
                ot_wall += dw
        if sl_wall > 0.0:
            sl_pct = sl_cpu / sl_wall * 100.0
            ot_pct = (ot_cpu / ot_wall * 100.0) if ot_wall > 0.0 else float("nan")
            c8_v = "PASS" if sl_pct <= 10.0 else "FAIL"
            c8_sum = (f"쉬는 동안 평균 {sl_pct:.1f}% (기준≤10), "
                      f"그 밖 평균 {ot_pct:.1f}%")
        else:
            c8_v, c8_sum = "INFO", "쉬는 구간 표본 없음"
    else:
        c8_v, c8_sum = "INFO", "표본 또는 멈춤/재개 구간 부족"
    checks["C8"] = Check("C8", c8_v, c8_sum)

    # ── C9 쉬기 아닌 재시작 ─────────────────────────────────────────────────
    checks["C9"] = Check(
        "C9", "INFO",
        f"[REBOOT-SEED] 까닭=rest 외 {ev['reboot_non_rest']}줄, "
        f"system reboot {ev['system_reboot']}줄 (v0.5 에서는 재초기화 없음)")

    # ── C10 들림 장면 (들림 csv 줄이 있을 때만) ───────────────────────────────
    lift_periods = parse_lift_periods(inject_path)
    if lift_periods:
        checks["C10"] = Check("C10", "INFO", "v0.5 에서는 재초기화 없음")

    return checks


def render_report(checks, header_lines=None):
    lines = []
    if header_lines:
        lines.extend(header_lines)
        lines.append("")
    lines.append("| 검사 | 판정 | 내용 |")
    lines.append("|------|------|------|")
    keys = ["C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9"]
    if "C10" in checks:
        keys.append("C10")
    for key in keys:
        c = checks[key]
        lines.append(f"| {c.key} | {c.verdict} | {c.summary} |")
    return "\n".join(lines) + "\n"


def build_header(events, exp_pauses, rises, falls):
    return [
        f"- 노드 로그 끝: {events['log_end']:.2f}",
        f"- 기대 저속 시작(오름) {len(exp_pauses)}개 / want 오름 {len(rises)}개 / "
        f"want 내림 {len(falls)}개 / 실제 저속 시작 {len(events['pauses'])}개 / "
        f"실제 저속 끝 {len(events['resumes'])}개",
        "- v0.5: 재초기화 없음(깸→해·들림·시드 재시도 판정은 INFO)",
    ]


EXIT_FAIL = 1  # 검사 하나라도 FAIL 이면 이 종료 코드


def main(argv=None):
    p = argparse.ArgumentParser(description="rest pause toggle replay analyzer")
    p.add_argument("--log", required=True)
    p.add_argument("--inject", required=True)
    p.add_argument("--tum", required=True)
    p.add_argument("--proc", required=True)
    p.add_argument("--stationary", action="store_true")
    p.add_argument("--bag-duration", type=float, default=None)
    p.add_argument("--bag-end", type=float, default=None,
                   help="bag 끝 센서 시각 [s] (metadata starting_time + duration)")
    p.add_argument("--lift-hold-max", type=float, default=60.0,
                   help="들림 보류 상한 [s] (C10 D≥상한 판정용, 기본 60)")
    p.add_argument("--report", default=None)
    args = p.parse_args(argv)

    publishes, segments = parse_inject(args.inject)
    ev = parse_log(args.log)
    rises, falls, want_ivs, _ = simulate_expected(publishes, segments)
    nl_ivs = nonlinear_intervals(ev["init_ends"], ev["pauses"], ev["log_end"], ev["reboot_ts"])
    exp_pauses = expected_pauses(want_ivs, nl_ivs, ev["reboot_ts"])
    checks = analyze(args.log, args.inject, args.tum, args.proc,
                     stationary=args.stationary, bag_duration=args.bag_duration,
                     bag_end=args.bag_end, lift_hold_max=args.lift_hold_max)
    text = render_report(checks, build_header(ev, exp_pauses, rises, falls))
    sys.stdout.write(text)
    if args.report:
        d = os.path.dirname(os.path.abspath(args.report))
        if d:
            os.makedirs(d, exist_ok=True)
        with open(args.report, "w", encoding="utf-8") as f:
            f.write(text)
    # 자동 회귀에서 FAIL 이 성공으로 묻히지 않게 종료 코드로 알린다(PR #19 리뷰 P2):
    #   0 = FAIL 없음(PASS·INFO 만), 1 = FAIL 하나 이상(파이썬 예외로 죽어도 1), 2 = 인자 오류(argparse)
    failed = [k for k, c in checks.items() if c.verdict == "FAIL"]
    if not publishes:  # 주입기가 죽어 rest 를 한 번도 안 쐈으면 시험이 안 돈 것 — 통과로 두지 않는다
        failed.append("INJECT")
    if failed:
        sys.stderr.write("FAIL: " + ", ".join(sorted(failed)) + "\n")
        return EXIT_FAIL
    return 0


if __name__ == "__main__":
    sys.exit(main())
