# [SW1-1837] bias_separation.py 카메라–IMU 회전(R_BC) 처리 시험 — bag 없이 순수 계산만.
# 실행: source /opt/ros/humble/setup.bash && python3 -m pytest scripts/tests
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'eval'))

import bias_separation as bs  # noqa: E402

VIO_YAML = os.path.join(ROOT, 'config', 'elp_stereo_edie', 'vio_edie.yaml')
SCRIPT = os.path.join(ROOT, 'scripts', 'eval', 'bias_separation.py')


def Rz(psi):
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def mat_to_quat_xyzw(R):
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return [x, y, z, w]


def tilt_deg(R_wb):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R_wb[2, 2])))))


@pytest.mark.parametrize('psi_deg', [0.0, 90.0, 200.0])
def test_round_trip_new_extrinsic_is_horizontal(psi_deg):
    r_bc = bs.load_r_bc(VIO_YAML)
    R_wb_true = Rz(math.radians(psi_deg))
    q = mat_to_quat_xyzw(R_wb_true @ r_bc)  # camera_pose 쿼터니언(카메라 자세)
    R_wb = bs._quat2R(q) @ r_bc.T
    assert tilt_deg(R_wb) < 0.01


@pytest.mark.parametrize('psi_deg', [0.0, 90.0, 200.0])
def test_round_trip_legacy_tilts_4_26_deg(psi_deg):
    r_bc_new = bs.load_r_bc(VIO_YAML)
    R_wb_true = Rz(math.radians(psi_deg))
    q = mat_to_quat_xyzw(R_wb_true @ r_bc_new)
    R_wb = bs._quat2R(q) @ bs.R_BC_LEGACY.T
    assert tilt_deg(R_wb) == pytest.approx(4.26, abs=0.01)


def _write(tmp_path, name, text):
    p = tmp_path / name
    p.write_text(text, encoding='utf-8')
    return str(p)


MAT_BODY = """extrinsicRotation: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 0.0000000000,  0.5736049112,  0.8191321052,
          -1.0000000000,  0.0000000000,  0.0000000000,
           0.0000000000, -0.8191321052,  0.5736049112]
extrinsicTranslation: !!opencv-matrix
   rows: 3
   cols: 1
   dt: d
   data: [0.1, 0.2, 0.3]
"""


def test_load_r_bc_with_and_without_yaml_header(tmp_path):
    r0 = bs.load_r_bc(VIO_YAML)
    with_hdr = _write(tmp_path, 'with.yaml', '%YAML:1.0\n---\n' + MAT_BODY)
    no_hdr = _write(tmp_path, 'without.txt', MAT_BODY)
    np.testing.assert_allclose(bs.load_r_bc(with_hdr), r0, atol=1e-9)
    np.testing.assert_allclose(bs.load_r_bc(no_hdr), r0, atol=1e-9)


@pytest.mark.parametrize('bad', [
    'extrinsicRotation: !!opencv-matrix\n  rows: 3\n  cols: 3\n  dt: d\n'
    '  data: [2., 0., 0., 0., 1., 0., 0., 0., 1.]\n',
    'extrinsicRotation: !!opencv-matrix\n  rows: 3\n  cols: 3\n  dt: d\n'
    '  data: [-1., 0., 0., 0., 1., 0., 0., 0., 1.]\n',
])
def test_load_r_bc_rejects_non_rotation(tmp_path, bad):
    p = _write(tmp_path, 'bad.yaml', '%YAML:1.0\n' + bad)
    with pytest.raises(ValueError):
        bs.load_r_bc(p)


def test_load_r_bc_rejects_missing_key(tmp_path):
    p = _write(tmp_path, 'nokey.yaml', '%YAML:1.0\nother: 1\n')
    with pytest.raises(ValueError):
        bs.load_r_bc(p)


def _run_cli(*args):
    return subprocess.run([sys.executable, SCRIPT, *args],
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE)


def test_cli_requires_exactly_one_rbc_arg():
    no_arg = _run_cli('bag', 'a.tum')
    assert no_arg.returncode == 2
    two_args = _run_cli('bag', 'a.tum', '--rbc-legacy', '--extrinsic', VIO_YAML)
    assert two_args.returncode == 2
    two_rbc = _run_cli('bag', 'a.tum', '--rbc-legacy', '--rbc', '1,0,0,0,1,0,0,0,1')
    assert two_rbc.returncode == 2


# ---- critic 1차(REVISE) 반영: 로봇 Kalibr 파일 모양·블록 경계·NaN·stationary 평가 입력 ----
ROBOT_EXTRINSIC = """%YAML:1.0
# 카메라–IMU 외부값 = 로봇에서 Kalibr 로 잰 값 (주석에 extrinsicRotation: [1, 2] 가 있어도 속지 않아야 한다)
robot_id: "4"
source: "kalibr"
extrinsicRotation: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 0.00446122,  0.55516174,  0.83173045,
          -0.99998884,  0.00376815,  0.00284856,
          -0.00155268, -0.83173387,  0.55517236]
extrinsicTranslation: !!opencv-matrix
   rows: 3
   cols: 1
   dt: d
   data: [0.15743242, 0.02787219, -0.07549096]
td: 0.03523902319346877
"""


def test_load_extrinsic_reads_robot_kalibr_file(tmp_path):
    R, t = bs.load_extrinsic(_write(tmp_path, 'extrinsic.yaml', ROBOT_EXTRINSIC))
    assert R[0, 1] == pytest.approx(0.55516174)
    np.testing.assert_allclose(t, [0.15743242, 0.02787219, -0.07549096])
    # vio_edie.yaml 기본값과 약 1.3° 다르다 — 어느 파일을 주느냐가 평가 결과를 바꾸는 크기(리뷰 P2-2 와 같은 종류)
    R_cfg = bs.load_r_bc(VIO_YAML)
    ang = math.degrees(math.acos(min(1.0, (np.trace(R.T @ R_cfg) - 1) / 2)))
    assert 1.0 < ang < 1.6


def test_load_extrinsic_data_on_next_line(tmp_path):
    body = ('extrinsicRotation: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n   data:\n'
            '      [ 1., 0., 0., 0., 1., 0., 0., 0., 1. ]\n')
    R, t = bs.load_extrinsic(_write(tmp_path, 'nl.yaml', '%YAML:1.0\n' + body))
    np.testing.assert_allclose(R, np.eye(3))
    assert t is None


def test_load_extrinsic_does_not_steal_next_matrix_data(tmp_path):
    # 회전 블록에 data 가 없으면 다음 행렬(이동)의 data 를 읽지 말고 오류
    body = ('extrinsicRotation: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n'
            'extrinsicTranslation: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n'
            '   data: [1., 0., 0., 0., 1., 0., 0., 0., 1.]\n')
    with pytest.raises(ValueError):
        bs.load_extrinsic(_write(tmp_path, 'steal.yaml', '%YAML:1.0\n' + body))


def test_load_extrinsic_rejects_nan(tmp_path):
    body = ('extrinsicRotation: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n'
            '   data: [nan, 0., 0., 0., 1., 0., 0., 0., 1.]\n')
    with pytest.raises(ValueError):
        bs.load_extrinsic(_write(tmp_path, 'nan.yaml', '%YAML:1.0\n' + body))


def test_shipped_vio_yaml_keeps_camera_pose_off():
    # 운영 설정은 카메라 자세를 내지 않는다(평가 스크립트는 사본만 바꾼다)
    with open(VIO_YAML, encoding='utf-8') as f:
        lines = [ln.strip() for ln in f if ln.startswith('publish_camera_pose:')]
    assert lines == ['publish_camera_pose: 0']


STATIONARY = os.path.join(ROOT, 'scripts', 'eval', 'dynobs_stationary_eval.py')


def test_stationary_eval_requires_extrinsic_source(tmp_path):
    r = subprocess.run([sys.executable, STATIONARY, 'a.tum'], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert r.returncode == 2
    rot_only = MAT_BODY.split('extrinsicTranslation')[0]
    no_t = _write(tmp_path, 'not.yaml', '%YAML:1.0\n' + rot_only)  # 회전만 있고 이동 없음
    r2 = subprocess.run([sys.executable, STATIONARY, '--extrinsic', no_t, 'a.tum'],
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert r2.returncode == 2


def test_stationary_body_states_uses_given_extrinsic(tmp_path):
    sys.path.insert(0, os.path.join(HERE, '..', 'eval'))
    import dynobs_stationary_eval as dse
    R, t = bs.load_extrinsic(_write(tmp_path, 'extrinsic.yaml', ROBOT_EXTRINSIC))
    rows = []
    for k, psi in enumerate((0.0, 0.7, 2.0)):
        R_wb = Rz(psi)
        p_wb = np.array([0.1 * k, 0.0, 0.0])
        R_wc = R_wb @ R
        p_wc = p_wb + R_wb @ t
        rows.append([float(k), *p_wc, *mat_to_quat_xyzw(R_wc)])
    A = np.array(rows)
    _, _, yaw, z = dse.body_states(A, R, t)
    np.testing.assert_allclose(np.unwrap(yaw), [0.0, 0.7, 2.0], atol=1e-6)
    np.testing.assert_allclose(z - z[0], 0.0, atol=1e-9)  # 수평 이동이면 축 높이 그대로
