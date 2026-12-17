#!/usr/bin/env python3
"""[SW1-1837] 정지+동적 장애물 실험 평가 — 참값=무운동(로봇 정지 녹화 전제).
사용: dynobs_stationary_eval.py (--extrinsic <yaml> | --legacy) <tum1> [tum2 ...]
  --extrinsic: 그 궤적을 만든 VINS 가 실제로 쓴 카메라-IMU 외부값 파일(기동 로그 "robot extrinsic applied <- <경로>"
               의 파일 — dynobs_eval.sh 는 <로그 폴더>/extrinsic_used.yaml 로 남김, 그 줄이 없으면 그 실행의 config_file).
  --legacy   : 옛 vio_edie.yaml 값(2026-07 무렵 궤적용).
기준 자세/위치 = 각 run의 초반 3~8s 평균(초기화 과도 제외).
출력: 2s 버킷 |Δyaw|·|Δxy|·|Δz| 타임라인 + run 요약(피크·종점) + 판정.
판정선 근거: 재생 노이즈 바닥 실측 0.003m/0.04°(v8 정지 창) 대비 25~30배 여유.
프로토콜: scratchpad/dynobs_protocol.md
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bias_separation import load_extrinsic  # noqa: E402 — 같은 외부값 읽기(SW1-2155)

# 카메라 pose(tum) → body 환산 외부값: 이제 --extrinsic 으로 받는다. 아래는 옛 vio_edie.yaml 값(--legacy 전용) —
# 새 설정·로봇 Kalibr 값으로 만든 궤적에 쓰면 자세가 1~4° 기울어 보인다(edie_localization PR #13 리뷰).
RIC_LEGACY = np.array([[0.06190178, 0.59267346, 0.80306061],
                       [-0.9955198, -0.02095485, 0.09220204],
                       [0.07147371, -0.80517021, 0.58872102]])
TIC_LEGACY = np.array([0.1866642923, 0.0206996488, -0.0955281329])
# IMU → 바퀴 축 중점 = vio_edie.yaml body_T_wheel 이동값(10-15 베타 하드웨어 기준, SW1-1959). 옛 판 .219 는 (0.09293, 0, -0.0941),
# 08-06 이전 값은 (0.1056, 0, -0.0941). 이 지표는 정지 중 변화량이라 이 값 차이의 영향은 mm 아래.
TIO = np.array([0.0908084, 0.0, -0.100187])


def q2R(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def body_states(A, ric, tic):
    """tum 행렬 → (t_rel, axle_xy[N,2], yaw[N], z[N]). ric·tic = 그 궤적을 만든 카메라→IMU 외부값."""
    t0 = A[0, 0]
    ax = np.zeros((len(A), 2))
    yaw = np.zeros(len(A))
    z = np.zeros(len(A))
    for i, a in enumerate(A):
        Rwb = q2R(*a[4:8]) @ ric.T
        P = a[1:4] - Rwb @ tic + Rwb @ TIO
        ax[i] = P[:2]
        z[i] = P[2]
        yaw[i] = math.atan2(Rwb[1, 0], Rwb[0, 0])
    return A[:, 0] - t0, ax, np.unwrap(yaw), z


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--extrinsic', metavar='YAML', help='그 궤적을 만든 VINS 가 쓴 카메라-IMU 외부값 파일')
    src.add_argument('--legacy', action='store_true', help='옛 vio_edie.yaml 외부값(RIC_LEGACY·TIC_LEGACY)')
    ap.add_argument('tums', nargs='+')
    args = ap.parse_args()
    if args.extrinsic:
        ric, tic = load_extrinsic(args.extrinsic)
        if tic is None:
            ap.error(f'extrinsicTranslation 없음: {args.extrinsic}')
        origin = args.extrinsic
    else:
        ric, tic, origin = RIC_LEGACY, TIC_LEGACY, '--legacy(옛 vio_edie.yaml)'
    print(f"외부값 출처={origin} RIC={[round(float(x), 6) for x in ric.flatten()]} TIC={[round(float(x), 6) for x in tic]}")
    for path in args.tums:
        A = np.array([[float(v) for v in l.split()] for l in open(path)])
        t, ax, yaw, z = body_states(A, ric, tic)
        ref = (t >= 3) & (t <= 8)
        if ref.sum() < 5:
            print(f"{path}: 기준 창(3~8s) 표본 부족 — skip")
            continue
        ax0 = ax[ref].mean(0)
        yaw0 = yaw[ref].mean()
        z0 = z[ref].mean()
        dxy = np.hypot(ax[:, 0] - ax0[0], ax[:, 1] - ax0[1])
        dyaw = np.degrees(yaw - yaw0)
        dz = z - z0
        print(f"\n═══ {path}  (길이 {t[-1]:.0f}s, 기준=3~8s 평균) ═══")
        print(f"{'t[s]':>5s} {'|Δxy|[m]':>9s} {'Δyaw[°]':>8s} {'Δz[m]':>7s}")
        for tb in range(0, int(t[-1]) + 1, 2):
            m = (t >= tb) & (t < tb + 2)
            if m.sum() < 2:
                continue
            print(f"{tb:5d} {dxy[m].max():9.3f} {dyaw[m][np.argmax(np.abs(dyaw[m]))]:8.2f} "
                  f"{dz[m][np.argmax(np.abs(dz[m]))]:7.3f}")
        i_pk_y = int(np.argmax(np.abs(dyaw)))
        i_pk_p = int(np.argmax(dxy))
        tail = t >= t[-1] - 5
        print(f"-- 요약: yaw 피크 {dyaw[i_pk_y]:+.2f}° @{t[i_pk_y]:.0f}s / "
              f"xy 피크 {dxy[i_pk_p]:.3f}m @{t[i_pk_p]:.0f}s / "
              f"종점(마지막 5s) yaw {dyaw[tail][np.argmax(np.abs(dyaw[tail]))]:+.2f}° · xy {dxy[tail].max():.3f}m")
        v_yaw = "합격(<1°)" if np.abs(dyaw).max() < 1.0 else ("취약 실증(≥2°)" if np.abs(dyaw).max() >= 2.0 else "회색지대(1~2°)")
        v_xy = "합격(<0.03)" if dxy.max() < 0.03 else ("취약 실증(≥0.05)" if dxy.max() >= 0.05 else "회색지대")
        print(f"-- 판정: yaw {v_yaw} / xy {v_xy}")


if __name__ == "__main__":
    main()
