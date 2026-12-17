#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 쉬기 멈춤 무작위 시험 분석기(ROS 불필요): 노드 로그·주입 csv·TUM·/proc 표본 csv → C1~C9 판정·보고서.
# 사용: rest_toggle_eval.py --log <log> --inject <csv> --tum <tum> --proc <csv>
#       [--stationary] [--bag-duration <s>] [--report <md>]
# 모든 시각 비교는 벽시계 epoch(로그 머리 시각·주입 csv). TUM 은 센서 시각이라 C6(과 C1 끝 확인)에만 쓴다.
# 기대 사건은 rest_pause.h 의 RestPauseDecider 를 그대로 옮긴 파이썬판을 0.2 s 격자로 돌려 만든다.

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
GRID_S = 0.2


class RestPauseDecider:
    """rest_pause.h RestPauseDecider 그대로."""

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


def simulate_expected(publishes, segments=None, grid_s=GRID_S):
    """0.2 s 격자로 decider 를 돌려 want 오름/내림과 참 구간을 만든다."""
    if not publishes:
        return [], [], [], []
    t0 = publishes[0][0]
    last_end = publishes[-1][0]
    if segments:
        last_end = max(last_end, segments[-1][0] + segments[-1][2])
    end_t = last_end + 0.5

    decider = RestPauseDecider()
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


LOG_TS_RE = re.compile(r"^\[(?:INFO|WARN|ERROR|DEBUG|FATAL)\]\s*\[([0-9]+(?:\.[0-9]+)?)\]")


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
    }
    if not path or not os.path.exists(path):
        return events
    crash_re = re.compile(r"Segmentation fault|SIGSEGV|Assertion|terminate called|core dumped")
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            events["crash_markers"] += len(crash_re.findall(line))
            if "[REBOOT-SEED]" in line and "까닭=rest" not in line:
                events["reboot_non_rest"] += 1
            if "system reboot" in line:
                events["system_reboot"] += 1
            m = LOG_TS_RE.match(line)
            if not m:
                continue
            t = float(m.group(1))
            if events["log_end"] is None or t > events["log_end"]:
                events["log_end"] = t
            if "system reboot" in line:
                events["reboot_ts"].append(t)
            if "[REST-PAUSE] 멈춤" in line:
                events["pauses"].append(t)
            elif "[REST-PAUSE] 재개" in line:
                rm = re.search(r"까닭=(awake|stale)", line)
                events["resumes"].append((t, rm.group(1) if rm else "?"))
            elif "[REST-PAUSE] 다시 섬" in line:
                # 새 로그는 "깸→해 X s(자료) 벽 Y s" — 합격선은 벽 값(백엔드 밀림 포함, 설계 v0.4)으로 본다
                wm = re.search(r"벽\s+([0-9]+(?:\.[0-9]+)?)\s*s", line)
                dm = re.search(r"깸→해\s+([0-9]+(?:\.[0-9]+)?)\s*s", line)
                v = float(wm.group(1)) if wm else (float(dm.group(1)) if dm else float("nan"))
                events["dawns"].append((t, v))
            elif "[REST-PAUSE] 거부" in line:
                events["rejects"].append(t)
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
    # 해가 선 구간은 다음 멈춤 또는 다음 VINS 자체 재부팅(failure detection) 중 먼저 오는 것에서 끝난다
    ends = sorted(list(pauses) + list(reboots))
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


def expected_pauses(want_intervals, nl_intervals, reboots=()):
    out = []
    for rise, fall in want_intervals:
        best = None
        for s, e in nl_intervals:
            cand = max(rise, s)
            # 해가 선 구간은 실제 멈춤에서 끝나는데, 그 멈춤이 격자 박자 차이로 기대보다 먼저 올 수 있다 — 한 칸 여유
            # 그 순간 바로 뒤 VINS 자체 재부팅이 나면 트래커가 잠금을 얻을 때 이미 INITIAL 이라 거부된다 → 다음 구간으로
            if any(cand - TICK_TOL_S <= rb <= cand + WAKE_TOL_S for rb in reboots):
                continue
            if cand < min(fall, e + TICK_TOL_S) - 1e-9:
                if best is None or cand < best:
                    best = cand
        if best is not None:
            out.append(best)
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
    rises, falls, want_intervals, pub_times = simulate_expected(publishes, segments)
    nl_ivs = nonlinear_intervals(ev["init_ends"], ev["pauses"], ev["log_end"], ev["reboot_ts"])
    exp_pauses = expected_pauses(want_intervals, nl_ivs, ev["reboot_ts"])
    pauses = ev["pauses"]
    resumes = ev["resumes"]
    dawns = ev["dawns"]
    tum = parse_tum(tum_path)
    proc = parse_proc(proc_path)

    checks = {}
    # 들림 장면이면 깸 뒤 일부러 기다린다(들린 동안 초기화 보류, 상한 lift_hold_max) — C1 창을 넓히고 C5 는 C10 에 맡긴다
    lift_mode = bool(parse_lift_periods(inject_path))
    deadlock_s = max(DAWN_DEADLOCK_S, lift_hold_max + 5.0) if lift_mode else DAWN_DEADLOCK_S

    # ── C1 교착 0 ────────────────────────────────────────────────────────────
    c1_problems = []
    log_end = ev["log_end"]
    for r, why in resumes:
        if log_end - r <= deadlock_s:
            continue
        ok = any(r - 1e-6 <= dt <= r + deadlock_s + 1e-6 for dt, _ in dawns)
        if not ok:
            c1_problems.append(f"재개 {r:.2f} 뒤 {deadlock_s:.0f}s 안 다시 섬 없음")
    if ev["crash_markers"] != 0:
        c1_problems.append(f"crash 표지 {ev['crash_markers']}개")
    tum_note = ""
    # bag 끝(센서 시각)은 metadata 의 시작+길이로 받는 게 맞다 — TUM 첫 줄은 초기화가 끝난 뒤라
    #   "TUM 첫 시각 + 길이" 는 초기화 시간만큼 늦게 잡혀 거짓 FAIL 을 낸다(bag_end 없을 때만 대신 씀).
    if (bag_end is not None) or (bag_duration is not None and bag_duration > 0):
        if not tum:
            c1_problems.append("TUM 비어 있음")
        else:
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
        ("교착·crash 0" + tum_note) if not c1_problems else "; ".join(c1_problems))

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
                f"짧은 rest [{seg_t0:.2f},{seg_t1:.2f}) 안 멈춤 {len(inside)}개")
    checks["C2"] = Check(
        "C2", "PASS" if not blink_fail else "FAIL",
        (f"want 참 안 된 rest {blink_checked}구간에 멈춤 0")
        if not blink_fail else "; ".join(blink_fail[:5]))

    # ── C3 멈춤 맞춤 ─────────────────────────────────────────────────────────
    c3_problems = []
    retry_note = 0

    def c3_window_end(e):
        # 기대 시각 근처에 거부 로그가 있으면(시드 재료 늦음) 재시도 간격 1 s × 2 + 여유까지 허용
        if any(e - TICK_TOL_S <= rj <= e + WAKE_TOL_S + 1e-6 for rj in ev["rejects"]):
            return e + 2.0 + WAKE_TOL_S
        return e + WAKE_TOL_S
    for e in exp_pauses:
        end = c3_window_end(e)
        hits = [p for p in pauses if e - TICK_TOL_S <= p <= end + 1e-6]
        if hits and end > e + WAKE_TOL_S and hits[0] > e + WAKE_TOL_S:
            retry_note += 1
        if len(hits) != 1:
            c3_problems.append(f"기대 {e:.2f} 창에 멈춤 {len(hits)}개")
    unmatched = []
    for p in pauses:
        if not any(e - TICK_TOL_S <= p <= c3_window_end(e) + 1e-6 for e in exp_pauses):
            unmatched.append(p)
    if unmatched:
        c3_problems.append("기대 없는 멈춤 " + ",".join(f"{p:.2f}" for p in unmatched[:5]))
    checks["C3"] = Check(
        "C3", "PASS" if not c3_problems else "FAIL",
        f"기대 멈춤 {len(exp_pauses)}개, 실제 {len(pauses)}개 일치"
        + (f" (그중 {retry_note}개는 시드 재료 늦어 거부 뒤 재시도로 멈춤)" if retry_note else "")
        if not c3_problems else "; ".join(c3_problems[:6]))

    # ── C4 깸 맞춤 ───────────────────────────────────────────────────────────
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
            c4_problems.append(f"내림 {f:.2f} 창에 재개 없음")
        elif not any(rw == exp_why for _, rw in hits):
            got = ",".join(rw for _, rw in hits)
            c4_problems.append(f"내림 {f:.2f} 까닭 기대={exp_why} 실제={got}")
    checks["C4"] = Check(
        "C4", "PASS" if not c4_problems else "FAIL",
        f"멈춤 뒤 내림 {c4_checked}개 재개 시각·까닭 일치"
        if not c4_problems else "; ".join(c4_problems[:6]))

    # ── C5 깸→해 ─────────────────────────────────────────────────────────────
    vals = [v for _, v in dawns if not math.isnan(v)]
    if vals:
        med = statistics.median(vals)
        p90 = percentile_nearest(vals, 0.9)
        mx = max(vals)
        c5_sum = (f"n={len(vals)} 중앙값={med:.2f}s p90={p90:.2f}s 최대={mx:.2f}s"
                  + (" (정지: 최대≤2.0s)" if stationary else ""))
        if stationary:
            c5_v = "PASS" if mx <= 2.0 else "FAIL"
            if c5_v == "FAIL":
                c5_sum += " — 최대 2.0s 초과"
        else:
            c5_v = "INFO"
    else:
        c5_sum = "다시 섬 기록 없음"
        if stationary:
            c5_v = "PASS" if not pauses else "FAIL"
        else:
            c5_v = "INFO"
    if lift_mode and c5_v == "FAIL":
        c5_v, c5_sum = "INFO", c5_sum + " — 들림 장면: 들린 동안 일부러 보류하므로 C10 이 판정"
    checks["C5"] = Check("C5", c5_v, c5_sum)

    # ── C6 좌표 이어짐 ────────────────────────────────────────────────────────
    gaps = []
    for i in range(len(tum) - 1):
        dt = tum[i + 1][0] - tum[i][0]
        if dt > 0.5:
            a, b = tum[i], tum[i + 1]
            dpos = math.sqrt((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2 + (b[3] - a[3]) ** 2)
            y1 = yaw_deg(a[4], a[5], a[6], a[7])
            y2 = yaw_deg(b[4], b[5], b[6], b[7])
            dyaw = wrap_deg(y2 - y1)
            gaps.append((a[0], b[0], dt, dpos, dyaw))
    if gaps:
        max_pos = max(g[3] for g in gaps)
        max_yaw = max(g[4] for g in gaps)
        c6_sum = (f"틈 {len(gaps)}개(실제 멈춤 {len(pauses)}개), "
                  f"최대 위치차 {max_pos:.3f}m·yaw차 {max_yaw:.2f}°")
        if stationary:
            ok = all(g[3] < 0.05 and g[4] < 1.0 for g in gaps)
            c6_v = "PASS" if ok else "FAIL"
            if not ok:
                bad = [g for g in gaps if not (g[3] < 0.05 and g[4] < 1.0)]
                c6_sum += f" — 기준 넘음 {len(bad)}개(첫 {bad[0][0]:.2f}: " \
                          f"{bad[0][3]:.3f}m/{bad[0][4]:.2f}°)"
        else:
            c6_v = "INFO"
    else:
        c6_sum = f"틈 없음(실제 멈춤 {len(pauses)}개)"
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
        f"system reboot {ev['system_reboot']}줄")

    # ── C10 들림 장면 (들림 csv 줄이 있을 때만) ───────────────────────────────
    lift_periods = parse_lift_periods(inject_path)
    if lift_periods:
        c10_problems = []
        c10_parts = []
        for lp in lift_periods:
            start, end, D = lp["start"], lp["end"], lp["D"]
            wake = None
            cand = [r for r, _ in resumes if abs(r - start) <= 3.0]
            if cand:
                wake = min(cand, key=lambda r: abs(r - start))
            else:
                candf = [f for f, _ in falls if abs(f - start) <= 3.0]
                if candf:
                    wake = min(candf, key=lambda f: abs(f - start))
                else:
                    wake = start
            first = None
            for t, _ in dawns:
                if t >= wake - 1e-6:
                    first = t
                    break
            if D < lift_hold_max:
                lo, hi = end, end + 3.0
                tag = f"D={D:g} [{end:.1f}+3s]"
            else:
                lo, hi = wake + lift_hold_max, wake + lift_hold_max + 3.0
                tag = f"D={D:g} 상한{wake + lift_hold_max:.1f}+3s"
            if first is None:
                c10_problems.append(f"{tag}: 깸 {wake:.2f} 뒤 다시 섬 없음")
            elif not (lo - 1e-6 <= first <= hi + 1e-6):
                c10_problems.append(
                    f"{tag}: 첫 다시 섬 {first:.2f} 이 [{lo:.2f},{hi:.2f}] 밖")
            forbid_end = min(end, wake + lift_hold_max)
            inside = [t for t, _ in dawns
                      if start - 1e-6 <= t < forbid_end - 1e-9]
            if inside:
                c10_problems.append(
                    f"{tag}: 들린 동안 다시 섬 {len(inside)}개(첫 {inside[0]:.2f})")
            c10_parts.append(f"{tag}->{first:.2f}" if first is not None else f"{tag}->없음")
        checks["C10"] = Check(
            "C10", "PASS" if not c10_problems else "FAIL",
            "; ".join(c10_problems[:6]) if c10_problems else "들림 " + ", ".join(c10_parts))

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
        f"- 기대 멈춤(오름) {len(exp_pauses)}개 / want 오름 {len(rises)}개 / "
        f"want 내림 {len(falls)}개 / 실제 멈춤 {len(events['pauses'])}개 / "
        f"실제 재개 {len(events['resumes'])}개 / 다시 섬 {len(events['dawns'])}개",
        f"- 거부 로그 {len(events['rejects'])}줄(60 s 스로틀 — 참고)",
    ]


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
    return 0


if __name__ == "__main__":
    sys.exit(main())
