#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 쉬기(rest) 신호 주입기 — /edie/system/rest_mode 로 rest/awake/sleep 을 낸다.
# 사용: rest_toggle_injector.py [--scenario random|lift] --seed <n> [--toggles 100] [--lead-s 25] --out <csv> [--plan-only]
#   random(기본): rest/비쉬기 무작위 교대. 일정은 seed 로 결정적: lead-s 초 awake, 그 뒤 toggles 번 교대, 끝에 awake 10 s.
#   lift: 고정 일정 — lead-s 초 awake, 그 뒤 D=3·12·70 마다 rest 8 s → awake 와 동시에 lift LIFTED D 초 1 Hz
#         → 이어서 GROUNDED 15 s 1 Hz (그동안 rest_mode 는 awake 5 Hz). 시작 전 GROUNDED 1회 발행.
#   --plan-only 는 ROS 없이 일정(segment 줄)만 csv 로 쓴다. 실제 실행은 rclpy 노드로 발행 + 발행 기록.
#   csv: 발행마다 "<wall_s>,<kind>,<data>" (들림은 "<wall_s>,lift,<STATE>"),
#        구간 시작마다 "<wall_s>,segment,<kind>,<planned_s>" (들림 구간은 segment,lift,<D>).
import argparse
import csv
import random
import sys
import time

TOPIC = "/edie/system/rest_mode"
LIFT_TOPIC = "/edie/localization/lift"
PUB_PERIOD_S = 0.2
LIFT_PUB_PERIOD_S = 1.0
LIFT_DS = (3.0, 12.0, 70.0)
LIFT_REST_S = 8.0
LIFT_GROUNDED_S = 15.0


def build_plan(seed, toggles, lead_s, tail_s=10.0):
    """결정적 일정 목록 [{kind, data, dur}] 반환. kind: awake|rest|silence|unknown."""
    rng = random.Random(seed)
    plan = [{"kind": "awake", "data": "awake", "dur": float(lead_s), "role": "lead"}]

    for i in range(int(toggles)):
        if i % 2 == 0:
            r = rng.random()
            if r < 0.25:
                dur = rng.uniform(0.3, 1.8)
            elif r < 0.75:
                dur = rng.uniform(2.5, 6.0)
            else:
                dur = rng.uniform(6.0, 15.0)
            plan.append({"kind": "rest", "data": "rest", "dur": dur, "role": "toggle"})
        else:
            r = rng.random()
            if r < 0.80:
                kind, data = "awake", "awake"
            elif r < 0.92:
                kind, data = "silence", ""
            else:
                kind, data = "unknown", "sleep"
            r2 = rng.random()
            dur = rng.uniform(0.3, 1.5) if r2 < 0.30 else rng.uniform(2.0, 6.0)
            plan.append({"kind": kind, "data": data, "dur": dur, "role": "toggle"})

    plan.append({"kind": "awake", "data": "awake", "dur": float(tail_s), "role": "tail"})
    return plan


def build_lift_plan(lead_s, tail_s=10.0):
    """고정 들림 시나리오 일정 [{kind, data, dur, role}] — kind: awake|rest|lift|grounded."""
    plan = [{"kind": "awake", "data": "awake", "dur": float(lead_s), "role": "lead"}]
    for D in LIFT_DS:
        plan.append({"kind": "rest", "data": "rest", "dur": LIFT_REST_S, "role": "toggle"})
        plan.append({"kind": "lift", "data": "LIFTED", "dur": float(D), "role": "lift"})
        plan.append({"kind": "grounded", "data": "GROUNDED", "dur": LIFT_GROUNDED_S,
                     "role": "grounded"})
    plan.append({"kind": "awake", "data": "awake", "dur": float(tail_s), "role": "tail"})
    return plan


def build_lift_json(state, lift_seq, wall_s, session_start_s):
    """lift_json.hpp BuildJson 과 같은 키 순서·형식(schema 1)의 JSON 문자열."""
    return (
        '{"schema":1'
        ',"session":"inj"'
        f',"stamp":{wall_s:.3f}'
        f',"state":"{state}"'
        f',"lift_seq":{int(lift_seq)}'
        ',"last_lift":null'
        ',"inputs_ok":{"imu":true,"odom":true,"dock_state":true,"touch":true,"clock":true}'
        ',"touch_gate":false'
        ',"judging":true'
        f',"last_imu_stamp":{wall_s:.3f}'
        f',"data_session_start":{session_start_s:.3f}'
        ',"self_motion":{"enable":false,"active":false,"src":"none","d_gated":0,"last_d_gated":null}'
        '}'
    )


def build_script_plan(spec):
    """'awake:8,rest:20.7,awake:300' → 고정 일정. 깸 직후 곧 움직이는 장면처럼 시각을 정해 재현할 때 쓴다."""
    plan = []
    for part in [x for x in spec.split(",") if x.strip()]:
        kind, dur = part.strip().split(":")
        kind = kind.strip()
        if kind not in ("awake", "rest", "silence"):
            raise ValueError(f"script 종류 모름: {kind}")
        plan.append({"kind": kind, "data": "" if kind == "silence" else kind,
                     "dur": float(dur), "role": "toggle"})
    if not plan:
        raise ValueError("script 일정이 비었음")
    return plan


def plan_segments_with_times(plan, start_wall=0.0):
    """[{kind, data, dur, role, t0}] — start_wall 기준 구간 시작 시각."""
    out = []
    t = start_wall
    for seg in plan:
        item = dict(seg)
        item["t0"] = t
        out.append(item)
        t += seg["dur"]
    return out


def write_plan_only(path, plan):
    with open(path, "w", newline="", encoding="utf-8") as f:
        t = 0.0
        for seg in plan:
            f.write(f"{t:.6f},segment,{seg['kind']},{seg['dur']:.6f}\n")
            t += seg["dur"]


def parse_args(argv):
    p = argparse.ArgumentParser(description="rest_mode injector (random toggles or lift scenario)")
    p.add_argument("--scenario", choices=("random", "lift", "script"), default="random",
                   help="random=무작위 rest/awake (기본), lift=고정 들림 장면, script=--script 로 준 고정 일정")
    p.add_argument("--script", default="",
                   help='script 장면 일정 "종류:초,..." (종류 = awake|rest|silence), 예 "awake:8,rest:20.7,awake:300"')
    p.add_argument("--seed", type=int, default=None,
                   help="무작위 모드 일정 씨앗(필수)")
    p.add_argument("--toggles", type=int, default=100,
                   help="쉬기↔비쉬기 교대 구간 수 (기본 100)")
    p.add_argument("--lead-s", type=float, default=25.0,
                   help="처음 awake 만 내며 VINS 초기화를 기다리는 시간 [s] (기본 25)")
    p.add_argument("--out", required=True, help="기록 csv 경로")
    p.add_argument("--plan-only", action="store_true",
                   help="ROS 없이 일정(segment 줄)만 csv 로 쓰고 끝")
    args, _ = p.parse_known_args(argv)
    return args


def run_node(args, plan):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from std_msgs.msg import String

    class Injector(Node):
        def __init__(self):
            super().__init__("rest_toggle_injector")
            # mind 와 같은 QoS: reliable, KeepLast(1), volatile
            qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.VOLATILE)
            self.pub = self.create_publisher(String, TOPIC, qos)
            # 들림 토픽은 도킹·T3 와 같은 latched QoS
            lift_qos = QoSProfile(depth=1,
                                  reliability=ReliabilityPolicy.RELIABLE,
                                  history=HistoryPolicy.KEEP_LAST,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.lift_pub = self.create_publisher(String, LIFT_TOPIC, lift_qos)

    rclpy.init(args=sys.argv)
    node = Injector()
    out = open(args.out, "w", encoding="utf-8", buffering=1)

    def spin_until(target):
        while True:
            rem = target - time.time()
            if rem <= 0.0:
                return
            rclpy.spin_once(node, timeout_sec=min(rem, 0.05))

    def emit(kind, data, wall_s):
        msg = String()
        msg.data = data
        node.pub.publish(msg)
        out.write(f"{wall_s:.6f},{kind},{data}\n")

    def emit_lift(state, lift_seq, wall_s, session_start_s):
        msg = String()
        msg.data = build_lift_json(state, lift_seq, wall_s, session_start_s)
        node.lift_pub.publish(msg)
        out.write(f"{wall_s:.6f},lift,{state}\n")

    try:
        start_wall = time.time()
        if args.scenario == "lift":
            emit_lift("GROUNDED", 0, time.time(), start_wall)
        segs = plan_segments_with_times(plan, start_wall)
        lift_seq = 0
        for idx, seg in enumerate(segs):
            seg_t0 = seg["t0"]
            seg_t1 = seg_t0 + seg["dur"]
            spin_until(seg_t0)
            now = time.time()
            out.write(f"{now:.6f},segment,{seg['kind']},{seg['dur']:.6f}\n")
            if seg["kind"] == "silence":
                # 아무것도 내지 않는다 — 끊김을 만든다. 시작 표시만 한 줄.
                out.write(f"{now:.6f},silence_start,\n")
            elif seg["kind"] in ("lift", "grounded"):
                # 그동안 rest_mode 는 awake 5 Hz, 들림 토픽은 1 Hz
                state = "LIFTED" if seg["kind"] == "lift" else "GROUNDED"
                if seg["kind"] == "lift":
                    lift_seq += 1
                next_rest = seg_t0
                next_lift = seg_t0
                while True:
                    cand_rest = next_rest if next_rest < seg_t1 - 1e-9 else float("inf")
                    cand_lift = next_lift if next_lift < seg_t1 - 1e-9 else float("inf")
                    target = min(cand_rest, cand_lift)
                    if target == float("inf"):
                        break
                    spin_until(target)
                    now = time.time()
                    if now >= seg_t1:
                        break
                    while next_lift <= now + 1e-9 and next_lift < seg_t1 - 1e-9:
                        emit_lift(state, lift_seq, now, start_wall)
                        next_lift += LIFT_PUB_PERIOD_S
                    while next_rest <= now + 1e-9 and next_rest < seg_t1 - 1e-9:
                        emit("awake", "awake", now)
                        next_rest += PUB_PERIOD_S
            else:
                # 구간이 바뀌는 순간 즉시 1회(k=0), 뒤에 같은 값 5 Hz 반복
                k = 0
                while True:
                    target = seg_t0 + PUB_PERIOD_S * k
                    if target >= seg_t1 - 1e-9:
                        break
                    spin_until(target)
                    now = time.time()
                    if now >= seg_t1:
                        break
                    emit(seg["kind"], seg["data"], now)
                    k += 1
    except KeyboardInterrupt:
        pass
    finally:
        out.flush()
        out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.scenario == "lift":
        plan = build_lift_plan(args.lead_s)
    elif args.scenario == "script":
        plan = build_script_plan(args.script)
    else:
        if args.seed is None:
            sys.stderr.write("--seed is required for random scenario\n")
            return 2
        plan = build_plan(args.seed, args.toggles, args.lead_s)
    if args.plan_only:
        write_plan_only(args.out, plan)
        return 0
    return run_node(args, plan)


if __name__ == "__main__":
    sys.exit(main())
