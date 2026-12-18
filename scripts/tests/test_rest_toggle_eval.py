# 쉬기 저속 유지(v0.5) 무작위 재생 시험 도구 단위 시험(ROS 없음) — Decider·분석기 C1~C4·C6·주입기 일정.
# 실행: cd R && python3 -m pytest scripts/tests/test_rest_toggle_eval.py -q
import json
import math
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
EVAL_DIR = os.path.join(HERE, "..", "eval")
sys.path.insert(0, EVAL_DIR)

import rest_toggle_eval as ev  # noqa: E402
import rest_toggle_injector as inj  # noqa: E402

INJECTOR = os.path.join(EVAL_DIR, "rest_toggle_injector.py")

# ── RestDecider (rest_slow.h gtest 와 같은 장면) ─────────────────────────


def test_decider_never_received_is_false():
    d = ev.RestDecider()
    for i in range(50):
        assert d.update(0.2 * i, False, False, 0.0) is False
    d.reset()
    assert d.update(0.0, True, False, 0.0) is False


def test_decider_hold_two_seconds_before_true():
    d = ev.RestDecider()
    for i in range(9):
        t = 0.25 * i
        w = d.update(t, True, True, t)
        if t < 2.0:
            assert w is False
        else:
            assert w is True


def test_decider_awake_resets_immediately():
    d = ev.RestDecider()
    for i in range(11):
        d.update(0.25 * i, True, True, 0.25 * i)
    assert d.want is True
    assert d.update(3.0, False, True, 3.0) is False
    assert d.want is False
    assert d.exit_awake is True
    assert d.update(3.5, True, True, 3.5) is False
    assert d.update(5.25, True, True, 5.25) is False
    assert d.update(5.5, True, True, 5.5) is True


def test_decider_stale_resets_immediately():
    d = ev.RestDecider()
    for i in range(11):
        d.update(0.25 * i, True, True, 0.25 * i)
    assert d.want is True
    assert d.update(5.0, True, True, 2.5) is False
    assert d.want is False
    assert d.exit_awake is False
    assert d.update(5.5, True, True, 5.5) is False
    assert d.update(7.0, True, True, 7.0) is False
    assert d.update(7.5, True, True, 7.5) is True


def test_decider_alternating_never_pauses():
    d = ev.RestDecider()
    for i in range(200):
        t = 0.1 * i
        assert d.update(t, (i % 2) == 0, True, t) is False


# ── 가짜 입력 만들기 ──────────────────────────────────────────────────────────

BASE = 1000.0


def _write(path, text):
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    return str(path)


def _inject_csv(extra_rest=None):
    """lead awake 1s → rest 4s → awake 10s. extra_rest=(t0, dur) 이면 짧은 rest 구간을 덧붙인다."""
    lines = []
    lines.append(f"{BASE:.6f},segment,awake,1.000000")
    lines.append(f"{BASE:.6f},awake,awake")
    t_rest = BASE + 1.0
    lines.append(f"{t_rest:.6f},segment,rest,4.000000")
    for k in range(20):
        lines.append(f"{t_rest + 0.2 * k:.6f},rest,rest")
    t_awake = BASE + 5.0
    lines.append(f"{t_awake:.6f},segment,awake,10.000000")
    for k in range(50):
        lines.append(f"{t_awake + 0.2 * k:.6f},awake,awake")
    if extra_rest is not None:
        tr = BASE + extra_rest[0]
        lines.append(f"{tr:.6f},segment,rest,{extra_rest[1]:.6f}")
        n = int(extra_rest[1] / 0.2) + 1
        for k in range(n):
            lines.append(f"{tr + 0.2 * k:.6f},rest,rest")
        ta = tr + extra_rest[1]
        lines.append(f"{ta:.6f},segment,awake,5.000000")
        for k in range(25):
            lines.append(f"{ta + 0.2 * k:.6f},awake,awake")
    return "\n".join(lines) + "\n"


def _log_text(pause2=None, resume_t=None):
    lines = [
        "[INFO] [990.000000] [vins_init_diag]: [INIT-DIAG] init끝 세션#1 t=10.000 경로=static",
    ]
    pause_t = BASE + 3.1
    lines.append(
        f"[INFO] [{pause_t:.6f}] [vins_estimator]: [REST-SLOW] 저속 시작 1.0 Hz")
    r = BASE + 5.1 if resume_t is None else BASE + resume_t
    lines.append(
        f"[INFO] [{r:.6f}] [vins_estimator]: "
        "[REST-SLOW] 저속 끝 쉰 2.0 s 까닭=awake")
    if pause2 is not None:
        lines.append(
            f"[INFO] [{BASE + pause2:.6f}] [vins_estimator]: "
            "[REST-SLOW] 저속 시작 1.0 Hz")
    lines.append("[INFO] [1030.000000] [vins_estimator]: end")
    return "\n".join(lines) + "\n"


def _tum_text(jump=False):
    lines = []
    for i in range(111):
        t = 0.1 * i
        if jump and 5.0 + 1e-9 < t < 6.0 - 1e-9:
            continue  # 5.0 → 6.0 초 동안 TUM 이 끊긴 틈(재초기화 구간)
        x = 0.2 if (jump and t >= 6.0 - 1e-9) else 0.0
        lines.append(f"{t:.9f} {x:.6f} 0.000000 0.000000 0.0 0.0 0.0 1.0")
    return "\n".join(lines) + "\n"


def _proc_text():
    lines = ["wall_s,rss_kb,cpu_ticks"]
    for i in range(71):
        t = BASE + i
        lines.append(f"{t:.3f},102400,{1000 + i}")
    return "\n".join(lines) + "\n"


def _make_case(tmp_path, inject_text=None, log_text=None, tum_text=None,
               stationary=True, bag_duration=11.0):
    d = tmp_path
    inj_p = _write(d / "inject.csv", inject_text or _inject_csv())
    log_p = _write(d / "node.log", log_text or _log_text())
    tum_p = _write(d / "out.tum", tum_text or _tum_text())
    proc_p = _write(d / "proc.csv", _proc_text())
    return ev.analyze(log_p, inj_p, tum_p, proc_p,
                      stationary=stationary, bag_duration=bag_duration)


def test_all_core_checks_pass(tmp_path):
    res = _make_case(tmp_path)
    for key in ("C1", "C2", "C3", "C4", "C6"):
        assert res[key].verdict == "PASS", (key, res[key].summary)
    assert res["C5"].verdict == "INFO"
    assert "v0.5" in res["C5"].summary


def test_c1_passes_without_dawn(tmp_path):
    res = _make_case(tmp_path)
    assert res["C1"].verdict == "PASS"


def test_c2_fail_when_blink_rest_enters_slow(tmp_path):
    inj_text = _inject_csv(extra_rest=(16.0, 1.0))
    res = _make_case(tmp_path, inject_text=inj_text, log_text=_log_text(pause2=16.3))
    assert res["C2"].verdict == "FAIL"


def test_c4_fail_on_late_resume(tmp_path):
    res = _make_case(tmp_path, log_text=_log_text(resume_t=6.2))
    assert res["C4"].verdict == "FAIL"


def test_c6_fail_on_point_two_meter_jump(tmp_path):
    res = _make_case(tmp_path, tum_text=_tum_text(jump=True))
    assert res["C6"].verdict == "FAIL"
    assert "연속" in res["C6"].summary or "틈" in res["C6"].summary


def test_c6_accepts_one_hz_output_spacing(tmp_path):
    lines = []
    for i in range(12):
        lines.append(f"{float(i):.9f} 0.000000 0.000000 0.000000 0.0 0.0 0.0 1.0")
    res = _make_case(tmp_path, tum_text="\n".join(lines) + "\n")
    assert res["C6"].verdict == "PASS", res["C6"].summary
    assert "틈(>1.5s) 없음" in res["C6"].summary


# ── 주입기 --plan-only 일정 ────────────────────────────────────────────────────


def _read_segments(path):
    segs = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            p = line.strip().split(",")
            if len(p) == 4 and p[1] == "segment":
                segs.append((float(p[0]), p[2], float(p[3])))
    return segs


def test_plan_only_deterministic_and_ranges(tmp_path):
    toggles = 20
    p1 = str(tmp_path / "p1.csv")
    p2 = str(tmp_path / "p2.csv")
    for out in (p1, p2):
        r = subprocess.run(
            [sys.executable, INJECTOR, "--seed", "7", "--toggles", str(toggles),
             "--lead-s", "25", "--out", out, "--plan-only"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        assert r.returncode == 0, r.stderr.decode()
    with open(p1, encoding="utf-8") as f1, open(p2, encoding="utf-8") as f2:
        assert f1.read() == f2.read()

    segs = _read_segments(p1)
    # 처음 lead awake 25 s, 끝 awake 10 s, 가운데 toggles 개 교대 구간
    assert segs[0][1] == "awake" and segs[0][2] == pytest.approx(25.0)
    assert segs[-1][1] == "awake" and segs[-1][2] == pytest.approx(10.0)
    mid = segs[1:-1]
    assert len(mid) == toggles
    for i, (_, kind, dur) in enumerate(mid):
        if i % 2 == 0:
            assert kind == "rest"
            assert (0.3 - 1e-9 <= dur <= 1.8 + 1e-9) or (2.5 - 1e-9 <= dur <= 15.0 + 1e-9)
        else:
            assert kind in ("awake", "silence", "unknown")
            assert (0.3 - 1e-9 <= dur <= 1.5 + 1e-9) or (2.0 - 1e-9 <= dur <= 6.0 + 1e-9)
    # 구간 시작 시각이 앞 구간 길이의 누적과 맞는다
    t = 0.0
    for t0, _, dur in segs:
        assert t0 == pytest.approx(t, abs=1e-5)
        t += dur


def test_plan_only_lift_scenario_schedule(tmp_path):
    out = str(tmp_path / "lift.csv")
    r = subprocess.run(
        [sys.executable, INJECTOR, "--scenario", "lift", "--lead-s", "25",
         "--out", out, "--plan-only"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert r.returncode == 0, r.stderr.decode()
    segs = _read_segments(out)
    assert segs[0][1] == "awake" and segs[0][2] == pytest.approx(25.0)
    assert segs[-1][1] == "awake" and segs[-1][2] == pytest.approx(10.0)
    mid = segs[1:-1]
    expected = []
    for D in (3, 12, 70):
        expected += [("rest", 8.0), ("lift", float(D)), ("grounded", 15.0)]
    assert len(mid) == len(expected)
    for (_, kind, dur), (ek, ed) in zip(mid, expected):
        assert kind == ek and dur == pytest.approx(ed)
    t = 0.0
    for t0, _, dur in segs:
        assert t0 == pytest.approx(t, abs=1e-5)
        t += dur


def test_lift_json_build_has_buildjson_key_order():
    s = inj.build_lift_json("LIFTED", 2, 1000.123, 990.5)
    j = json.loads(s)
    assert list(j.keys()) == [
        "schema", "session", "stamp", "state", "lift_seq", "last_lift", "inputs_ok",
        "touch_gate", "judging", "last_imu_stamp", "data_session_start", "self_motion"]
    assert list(j["inputs_ok"].keys()) == ["imu", "odom", "dock_state", "touch", "clock"]
    assert j["session"] == "inj" and j["stamp"] == 1000.123 and j["state"] == "LIFTED"
    assert j["lift_seq"] == 2 and j["last_lift"] is None and j["judging"] is True
    assert all(j["inputs_ok"].values())


# ── C10 들림 장면 ────────────────────────────────────────────────────────────

def _lift_inject_csv(D=3.0, lift_start=BASE + 9.0):
    lines = [f"{BASE:.6f},lift,GROUNDED"]
    lines.append(f"{BASE:.6f},segment,awake,1.000000")
    lines.append(f"{BASE:.6f},awake,awake")
    t_rest = BASE + 1.0
    lines.append(f"{t_rest:.6f},segment,rest,8.000000")
    for k in range(40):
        lines.append(f"{t_rest + 0.2 * k:.6f},rest,rest")
    t_lift = lift_start
    lines.append(f"{t_lift:.6f},segment,lift,{D:.6f}")
    n_lift = int(D)
    for k in range(n_lift):
        lines.append(f"{t_lift + 1.0 * k:.6f},lift,LIFTED")
    t_ground = t_lift + D
    lines.append(f"{t_ground:.6f},segment,grounded,15.000000")
    for k in range(15):
        lines.append(f"{t_ground + 1.0 * k:.6f},lift,GROUNDED")
    # 그동안 rest_mode awake 5 Hz
    rest_n = int((D + 15.0) / 0.2)
    for k in range(rest_n):
        lines.append(f"{t_lift + 0.2 * k:.6f},awake,awake")
    t_tail = t_ground + 15.0
    lines.append(f"{t_tail:.6f},segment,awake,10.000000")
    for k in range(50):
        lines.append(f"{t_tail + 0.2 * k:.6f},awake,awake")
    return "\n".join(lines) + "\n"


def _lift_log_text(lift_start, resume_t):
    lines = [
        "[INFO] [990.000000] [vins_init_diag]: [INIT-DIAG] init끝 세션#1 t=10.000 경로=static",
        f"[INFO] [{BASE + 3.1:.6f}] [vins_estimator]: [REST-SLOW] 저속 시작 1.0 Hz",
        f"[INFO] [{resume_t:.6f}] [vins_estimator]: "
        "[REST-SLOW] 저속 끝 쉰 8.0 s 까닭=awake",
        "[INFO] [1100.000000] [vins_estimator]: end",
    ]
    return "\n".join(lines) + "\n"


def _lift_case(tmp_path, D=3.0):
    lift_start = BASE + 9.0
    inj_p = _write(tmp_path / "inject.csv", _lift_inject_csv(D=D, lift_start=lift_start))
    log_p = _write(tmp_path / "node.log", _lift_log_text(lift_start, lift_start + 0.1))
    tum_p = _write(tmp_path / "out.tum", _tum_text())
    proc_p = _write(tmp_path / "proc.csv", _proc_text())
    return ev.analyze(log_p, inj_p, tum_p, proc_p, stationary=True, bag_duration=11.0)


def test_c10_is_info_in_v05(tmp_path):
    res = _lift_case(tmp_path, D=3.0)
    assert res["C10"].verdict == "INFO", res["C10"].summary
    assert "v0.5" in res["C10"].summary


# ── 종료 코드(PR #19 리뷰 P2): FAIL 이 있으면 0 이 아니어야 자동 회귀가 실패를 잡는다 ──


def _main_args(tmp_path, log_text=None):
    d = tmp_path
    return ["--log", _write(d / "node.log", _log_text() if log_text is None else log_text),
            "--inject", _write(d / "inject.csv", _inject_csv()),
            "--tum", _write(d / "out.tum", _tum_text()),
            "--proc", _write(d / "proc.csv", _proc_text()),
            "--stationary", "--bag-duration", "11.0",
            "--report", str(d / "report.md")]


def test_main_exit_zero_when_no_fail(tmp_path):
    args = _main_args(tmp_path)
    checks = ev.analyze(args[1], args[3], args[5], args[7], stationary=True, bag_duration=11.0)
    assert not [k for k, c in checks.items() if c.verdict == "FAIL"]
    assert ev.main(args) == 0


def test_main_exit_nonzero_when_any_fail(tmp_path, capsys):
    args = _main_args(tmp_path, log_text=_log_text(resume_t=6.2))  # C4 FAIL 장면
    assert ev.main(args) == ev.EXIT_FAIL != 0
    assert "FAIL: C4" in capsys.readouterr().err


def test_main_exit_nonzero_when_injector_sent_nothing(tmp_path, capsys):
    # 주입기가 죽어 rest 를 한 번도 안 쐈으면 다른 검사가 PASS 여도 통과로 두지 않는다(critic)
    args = _main_args(tmp_path)
    args[3] = _write(tmp_path / "empty_inject.csv", "")
    assert ev.main(args) == ev.EXIT_FAIL
    assert "INJECT" in capsys.readouterr().err


def test_c1_fail_on_empty_tum_without_bag_length(tmp_path):
    d = tmp_path
    res = ev.analyze(_write(d / "node.log", _log_text()), _write(d / "inject.csv", _inject_csv()),
                     _write(d / "out.tum", ""), _write(d / "proc.csv", _proc_text()),
                     stationary=True, bag_duration=None)
    assert res["C1"].verdict == "FAIL" and "TUM 비어 있음" in res["C1"].summary


@pytest.mark.parametrize("key", ["C1", "C2", "C3", "C4", "C6", "C7", "C8"])
def test_main_exit_nonzero_for_fail_in_any_check(tmp_path, monkeypatch, key):
    # 어느 검사의 FAIL 이든 종료 코드로 나와야 한다(C4 한 장면만 보던 시험을 넓힘)
    real = ev.analyze

    def fake(*a, **k):
        res = real(*a, **k)
        res[key] = ev.Check(key, "FAIL", "시험용 FAIL")
        return res

    monkeypatch.setattr(ev, "analyze", fake)
    assert ev.main(_main_args(tmp_path)) == ev.EXIT_FAIL


# ── #19 재리뷰 P2: 빈 로그는 실패, 해가 선 뒤 유예(grace)를 기대 시각에 반영 ────────────


def _inject_rest(t0, dur, tail=10.0):
    """BASE 부터 awake t0 초 → rest dur 초 → awake tail 초(0.2 s 간격 발행)."""
    lines = [f"{BASE:.6f},segment,awake,{t0:.6f}"]
    lines += [f"{BASE + 0.2 * k:.6f},awake,awake" for k in range(int(t0 / 0.2))]
    tr = BASE + t0
    lines.append(f"{tr:.6f},segment,rest,{dur:.6f}")
    lines += [f"{tr + 0.2 * k:.6f},rest,rest" for k in range(int(dur / 0.2))]
    ta = tr + dur
    lines.append(f"{ta:.6f},segment,awake,{tail:.6f}")
    lines += [f"{ta + 0.2 * k:.6f},awake,awake" for k in range(int(tail / 0.2))]
    return "\n".join(lines) + "\n"


def _log_lines(*items, cfg_grace=None):
    out = []
    if cfg_grace is not None:
        out.append(f"[INFO] [{BASE - 20:.6f}] [vins_estimator]: REST_SLOW: 켬 topic=/edie/system/rest_mode "
                   f"stale=2.00s hold=2.00s hz=1.00 grace={cfg_grace:.1f}s")
    for t, msg in items:
        out.append(f"[INFO] [{BASE + t:.6f}] [vins_estimator]: {msg}")
    out.append(f"[INFO] [{BASE + 40:.6f}] [vins_estimator]: end")
    return "\n".join(out) + "\n"


def _case(tmp_path, inject_text, log_text):
    d = tmp_path
    return ev.analyze(_write(d / "node.log", log_text), _write(d / "inject.csv", inject_text),
                      _write(d / "out.tum", _tum_text()), _write(d / "proc.csv", _proc_text()),
                      stationary=True, bag_duration=None)


def test_main_exit_nonzero_on_empty_node_log(tmp_path, capsys):
    args = _main_args(tmp_path, log_text="")
    assert ev.main(args) == ev.EXIT_FAIL
    err = capsys.readouterr().err
    assert "C1" in err and "C3" in err


def test_expected_pauses_applies_init_grace():
    # 리뷰 예: rest=[10,30], 해가 선 구간=[12,40] → 노드는 12+5=17 s 에 저속 진입
    assert ev.expected_pauses([(10.0, 30.0)], [(12.0, 40.0)], grace_s=5.0) == [17.0]
    # rest 가 유예보다 먼저 끝나면 저속 진입 기대 없음
    assert ev.expected_pauses([(10.0, 15.0)], [(12.0, 40.0)], grace_s=5.0) == []


def test_c3_uses_grace_when_init_ends_during_rest(tmp_path):
    inj = _inject_rest(1.0, 15.0)  # rest 1~16 s → want 참 3~16 s
    init = (6.0, "[INIT-DIAG] init끝 세션#1 t=6.000 경로=static")
    ok = _case(tmp_path, inj, _log_lines(init, (11.0, "[REST-SLOW] 저속 시작 1.00 Hz"),
                                         (16.2, "[REST-SLOW] 저속 끝 쉰 5.2 s 까닭=awake")))
    assert ok["C3"].verdict == "PASS", ok["C3"].summary
    early = _case(tmp_path, inj, _log_lines(init, (6.2, "[REST-SLOW] 저속 시작 1.00 Hz"),
                                            (16.2, "[REST-SLOW] 저속 끝 쉰 10.0 s 까닭=awake")))
    assert early["C3"].verdict == "FAIL"  # 유예를 무시하고 바로 들어가면 틀림


def test_grace_read_from_node_config_line(tmp_path):
    inj = _inject_rest(1.0, 15.0)
    init = (6.0, "[INIT-DIAG] init끝 세션#1 t=6.000 경로=static")
    res = _case(tmp_path, inj, _log_lines(init, (9.0, "[REST-SLOW] 저속 시작 1.00 Hz"),
                                          (16.2, "[REST-SLOW] 저속 끝 쉰 7.2 s 까닭=awake"), cfg_grace=3.0))
    assert res["C3"].verdict == "PASS", res["C3"].summary  # 6+3=9 s


def test_c3_uses_grace_after_reinit_during_rest(tmp_path):
    # rest 가 이어지는 동안 VINS 가 스스로 재부팅하고 다시 해가 서면, 그때부터 다시 유예
    inj = _inject_rest(1.0, 20.0)  # want 참 3~21 s
    res = _case(tmp_path, inj, _log_lines(
        (0.0, "[INIT-DIAG] init끝 세션#1 t=0.000 경로=static"),
        (5.2, "[REST-SLOW] 저속 시작 1.00 Hz"),  # 첫 해 0 s + 유예 5 s
        (6.0, "system reboot"),
        (6.1, "[REST-SLOW] 저속 끝 쉰 0.9 s 까닭=reinit"),
        (8.0, "[INIT-DIAG] init끝 세션#2 t=8.000 경로=static"),
        (13.0, "[REST-SLOW] 저속 시작 1.00 Hz"),
        (21.2, "[REST-SLOW] 저속 끝 쉰 8.2 s 까닭=awake")))
    assert res["C3"].verdict == "PASS", res["C3"].summary


@pytest.mark.parametrize("reset_line", [
    "system reboot!",
    "[GAP-RESET] restart the estimator (seed capture + clearState)",
    "restart the estimator!",
])
def test_every_reset_path_splits_nonlinear_and_expects_reentry(tmp_path, reset_line):
    # 해를 내리는 세 경로 모두 구간을 끊어 재진입을 하나 더 기대해야 한다 — 빠지면 FAIL(critic)
    inj = _inject_rest(1.0, 20.0)
    head = [(0.0, "[INIT-DIAG] init끝 세션#1 t=0.000 경로=static"),
            (5.2, "[REST-SLOW] 저속 시작 1.00 Hz"),
            (6.0, reset_line),
            (6.1, "[REST-SLOW] 저속 끝 쉰 0.9 s 까닭=reinit"),
            (8.0, "[INIT-DIAG] init끝 세션#2 t=8.000 경로=static")]
    tail = [(21.2, "[REST-SLOW] 저속 끝 쉰 8.2 s 까닭=awake")]
    ok = _case(tmp_path, inj, _log_lines(*head, (13.0, "[REST-SLOW] 저속 시작 1.00 Hz"), *tail))
    assert ok["C3"].verdict == "PASS", ok["C3"].summary
    missed = _case(tmp_path, inj, _log_lines(*head, *tail))
    assert missed["C3"].verdict == "FAIL", missed["C3"].summary
