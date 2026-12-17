#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 쉬기(rest) 신호 무작위 주입기 — /edie/system/rest_mode 로 rest/awake/sleep 을 무작위 일정으로 낸다.
# 사용: rest_toggle_injector.py --seed <n> [--toggles 100] [--lead-s 25] --out <csv> [--plan-only]
#   --plan-only 는 ROS 없이 일정(segment 줄)만 csv 로 쓴다. 실제 실행은 rclpy 노드로 5 Hz 발행 + 발행 기록.
#   일정은 seed 로 결정적: 처음 lead-s 초는 awake, 그 뒤 rest/비쉬기 toggles 번 교대, 끝에 awake 10 s.
#   csv: 발행마다 "<wall_s>,<kind>,<data>", 구간 시작마다 "<wall_s>,segment,<kind>,<planned_s>".
import argparse
import csv
import random
import sys
import time

TOPIC = "/edie/system/rest_mode"
PUB_PERIOD_S = 0.2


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
    p = argparse.ArgumentParser(description="rest_mode random toggle injector")
    p.add_argument("--seed", type=int, required=True)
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

    try:
        start_wall = time.time()
        segs = plan_segments_with_times(plan, start_wall)
        for idx, seg in enumerate(segs):
            seg_t0 = seg["t0"]
            seg_t1 = seg_t0 + seg["dur"]
            spin_until(seg_t0)
            now = time.time()
            out.write(f"{now:.6f},segment,{seg['kind']},{seg['dur']:.6f}\n")
            if seg["kind"] == "silence":
                # 아무것도 내지 않는다 — 끊김을 만든다. 시작 표시만 한 줄.
                out.write(f"{now:.6f},silence_start,\n")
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
    plan = build_plan(args.seed, args.toggles, args.lead_s)
    if args.plan_only:
        write_plan_only(args.out, plan)
        return 0
    return run_node(args, plan)


if __name__ == "__main__":
    sys.exit(main())
