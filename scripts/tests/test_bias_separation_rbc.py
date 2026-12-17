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
