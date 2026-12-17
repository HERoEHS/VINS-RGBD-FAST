# [SW1-1962] edie_vslam.launch.py 가 edie_vision 캘리브 파일 경로를 VINS 의 camera_calib_file 로 넘기는지 확인.
# [SW1-1959] + 로봇 설정 폴더(camera/·vins/extrinsic.yaml) 먼저 찾기·extrinsic_file 넘기기.
# 값 읽기는 VINS(C++)가 한다 — 여기서는 "어느 파일을 넘기나"만 본다. 노드는 띄우지 않는다.
import importlib.util
import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = get_package_share_directory('vins_estimator')
CONFIG = os.path.join(SHARE, 'config', 'elp_stereo_edie', 'vio_edie.yaml')

P_LEFT = [401.5, 0.0, 330.25, 0.0, 0.0, 402.5, 260.75, 0.0, 0.0, 0.0, 1.0, 0.0]


@pytest.fixture
def mod():
    # 워크트리에서 돌 때는 시험 옆 소스의 launch 파일을 읽는다(설치본은 메인 ws 를 가리킬 수 있다).
    path = os.path.join(os.path.dirname(__file__), '..', 'launch', 'edie', 'edie_vslam.launch.py')
    if not os.path.isfile(path):
        path = os.path.join(SHARE, 'launch', 'edie', 'edie_vslam.launch.py')
    spec = importlib.util.spec_from_file_location('edie_vslam_under_test', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.fixture(autouse=True)
def robot_home(mod, monkeypatch, tmp_path):
    """[SW1-1959] 로봇 설정 폴더를 임시 HOME 아래로 — 실제 ~/.config/edie·/var/lib/edie 를 건드리지 않게.
    OS 판정은 바꿔치기해 실행 기기와 무관하게 Ubuntu(홈) 분기를 타게 한다(다른 분기는 각 시험이 따로 바꿔치기)."""
    home = tmp_path / 'home'
    home.mkdir()
    monkeypatch.setenv('HOME', str(home))
    monkeypatch.delenv('EDIE_CONFIG_ROOT', raising=False)
    os_release = tmp_path / 'os-release-ubuntu'
    os_release.write_text('NAME="Ubuntu"\n', encoding='utf-8')
    monkeypatch.setattr(mod, '_OS_RELEASE_PATHS', (str(os_release),))
    monkeypatch.setattr(mod, '_state_root_mounted', lambda: False)
    monkeypatch.setattr(mod, '_unknown_os_warned', False)
    return home / '.config' / 'edie'


def _make_vision(root, use_undistort=True, calib_name='pinhole_left_calib.yaml', make_calib=True):
    """가짜 /opt/edie/current/share/edie_vision 캘리브 (camera_v4l2.yaml 이 캘리브 이름을 가리킨다)."""
    d = root / 'edie_vision' / 'config' / 'gstreamer'
    d.mkdir(parents=True)
    (d / 'camera_v4l2.yaml').write_text(
        f'left:\n  calibration_file: {calib_name}\n  use_undistort: {str(use_undistort).lower()}\n')
    if make_calib:
        (d / calib_name).write_text(f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {P_LEFT}\n')
    return d


def _use_opt(mod, monkeypatch, tmp_path):
    monkeypatch.setattr(mod, '_OPT_SHARE_ROOT', str(tmp_path / 'opt'))


def test_calib_file_from_opt(mod, monkeypatch, tmp_path):
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file() == (str(d / 'pinhole_left_calib.yaml'), None)


def test_calibration_file_follows_camera_yaml(mod, monkeypatch, tmp_path):
    # vision 과 같은 규칙: camera_v4l2.yaml 옆의 left.calibration_file 을 읽는다(critic R1).
    d = _make_vision(tmp_path / 'opt', calib_name='robot_220_left.yaml')
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file()[0] == str(d / 'robot_220_left.yaml')


def test_unrectified_camera_gives_no_calib(mod, monkeypatch, tmp_path):
    # 원본(정류 전) 영상이면 P 를 쓰면 안 된다 → 넘기지 않음(VINS 는 vio_edie.yaml 값).
    _make_vision(tmp_path / 'opt', use_undistort=False)
    _use_opt(mod, monkeypatch, tmp_path)
    path, why = mod._vision_calib_file()
    assert path is None and 'use_undistort' in why


def test_missing_calib_file_gives_no_calib(mod, monkeypatch, tmp_path):
    _make_vision(tmp_path / 'opt', make_calib=False)
    _use_opt(mod, monkeypatch, tmp_path)
    path, why = mod._vision_calib_file()
    assert path is None and 'not found' in why


# ---- [SW1-1959] 로봇 설정 폴더 camera/ 먼저 ----

def _make_robot_calib(robot_dir, name='pinhole_left_calib.yaml'):
    d = robot_dir / 'camera'
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_text(f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {P_LEFT}\n')
    return d / name


def test_robot_calib_wins_over_image(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt')
    robot = _make_robot_calib(robot_home)
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file() == (str(robot), None)


def test_robot_calib_uses_name_from_camera_yaml(mod, monkeypatch, tmp_path, robot_home):
    # 이름은 camera_v4l2.yaml(/opt 우선)의 left.calibration_file — 다른 이름의 로봇 파일은 안 쓴다.
    d = _make_vision(tmp_path / 'opt', calib_name='robot_220_left.yaml')
    _make_robot_calib(robot_home)  # pinhole_left_calib.yaml — 이름이 다르다
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file()[0] == str(d / 'robot_220_left.yaml')
    robot = _make_robot_calib(robot_home, 'robot_220_left.yaml')
    assert mod._vision_calib_file()[0] == str(robot)


def test_missing_robot_calib_falls_back_and_creates_folder(mod, monkeypatch, tmp_path, robot_home):
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file() == (str(d / 'pinhole_left_calib.yaml'), None)
    # 빈 폴더만 만든다 — 기본값을 복사해 넣지 않는다(남의 값이 이 로봇 캘리브인 척하지 않게).
    assert (robot_home / 'camera').is_dir()
    assert list((robot_home / 'camera').iterdir()) == []


def test_unrectified_ignores_robot_calib(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt', use_undistort=False)
    _make_robot_calib(robot_home)
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file()[0] is None


def test_robot_config_dir_home_empty(mod, monkeypatch, tmp_path):
    monkeypatch.setenv('HOME', '')
    assert mod._robot_config_dir() == ''
    path, looked = mod._robot_config_file('vins', 'extrinsic.yaml')
    assert path is None and 'HOME empty' in looked
    # 그래도 이미지 기본값으로 뜬다(시작 거부 없음).
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    assert mod._vision_calib_file() == (str(d / 'pinhole_left_calib.yaml'), None)


def _fake_mounted(mod, monkeypatch, tmp_path, name='edieOS', mounted=True):
    fake = tmp_path / 'var_lib_edie'
    monkeypatch.setattr(mod, '_SYSTEM_STATE_ROOT', str(fake))
    monkeypatch.setattr(mod, '_os_name', lambda paths=None: name)
    monkeypatch.setattr(mod, '_state_root_mounted', lambda: mounted)
    return fake


def test_robot_config_dir_env_wins_over_os(mod, monkeypatch, tmp_path):
    _fake_mounted(mod, monkeypatch, tmp_path, 'edieOS', True)
    config = tmp_path / 'edie_state' / 'config'
    monkeypatch.setenv('EDIE_CONFIG_ROOT', str(config))
    assert mod._robot_config_dir() == str(config)


def test_robot_config_dir_env_relative_raises(mod, monkeypatch):
    monkeypatch.setenv('EDIE_CONFIG_ROOT', 'rel/config')
    with pytest.raises(ValueError, match='must be an absolute path'):
        mod._robot_config_dir()


def test_robot_config_dir_edieos_mounted_uses_var_lib(mod, monkeypatch, tmp_path):
    fake = _fake_mounted(mod, monkeypatch, tmp_path, 'edieOS', True)
    assert mod._robot_config_dir() == str(fake / 'config')
    path, looked = mod._robot_config_file('vins', 'extrinsic.yaml')
    assert path is None and looked == str(fake / 'config' / 'vins' / 'extrinsic.yaml')
    assert (fake / 'config' / 'vins').is_dir()


def test_robot_config_dir_edieos_unmounted_returns_empty(mod, monkeypatch, tmp_path):
    fake = _fake_mounted(mod, monkeypatch, tmp_path, 'edieOS', False)
    assert mod._robot_config_dir() == ''
    path, looked = mod._robot_config_file('vins', 'extrinsic.yaml')
    assert path is None and looked == '(no robot config dir: /var/lib/edie not mounted)'
    assert not fake.exists()


def test_robot_config_dir_ubuntu_uses_home(mod, monkeypatch, tmp_path, robot_home):
    assert mod._robot_config_dir() == str(robot_home)


def test_robot_config_dir_unknown_os_warns_once(mod, monkeypatch, tmp_path, robot_home):
    rec = _RecLog()
    monkeypatch.setattr(mod.launch_logging, 'get_logger', lambda name: rec)
    monkeypatch.setattr(mod, '_os_name', lambda paths=None: 'Yocto')
    monkeypatch.setattr(mod, '_unknown_os_warned', False)
    assert mod._robot_config_dir() == str(robot_home)
    assert mod._robot_config_dir() == str(robot_home)
    assert len(rec.warnings) == 1
    assert "unknown os-release NAME 'Yocto'" in rec.warnings[0]


def test_robot_config_dir_home_empty_reason(mod, monkeypatch):
    monkeypatch.setenv('HOME', '')
    assert mod._robot_config_dir() == ''
    assert mod._robot_config_file('camera', 'x.yaml') == (None, '(no robot config dir: HOME empty)')


class _RecLog:
    def __init__(self):
        self.warnings = []

    def warning(self, m):
        self.warnings.append(m)


@pytest.mark.parametrize('text, expected', [
    ('NAME="edieOS"\n', 'edieOS'),
    ("NAME='Ubuntu'\n", 'Ubuntu'),
    ('NAME="edieOS"\r\n', 'edieOS'),
    ('NAME=edieOS\n', 'edieOS'),
    ('PRETTY_NAME="edieOS 1.0"\n', ''),
    ('NAME="Ubuntu"\nPRETTY_NAME="Ubuntu 22.04"\n', 'Ubuntu'),
])
def test_os_name_parses_tmp_files(mod, tmp_path, text, expected):
    p = tmp_path / 'os-release'
    p.write_bytes(text.encode('utf-8'))
    assert mod._os_name(paths=(str(p),)) == expected


def test_os_name_first_missing_falls_back_to_second(mod, tmp_path):
    p2 = tmp_path / 'os-release2'
    p2.write_text('NAME="edieOS"\n', encoding='utf-8')
    assert mod._os_name(paths=(str(tmp_path / 'missing'), str(p2))) == 'edieOS'


def test_os_name_both_missing_returns_empty(mod, tmp_path):
    assert mod._os_name(paths=(str(tmp_path / 'a'), str(tmp_path / 'b'))) == ''


def test_robot_config_file_folder_create_failure_is_ignored(mod, monkeypatch, tmp_path):
    # HOME 이 파일이라 폴더를 못 만듦 → 예외 없이 (None, 찾아본 경로)
    home_file = tmp_path / 'home_is_file'
    home_file.write_text('x')
    monkeypatch.setenv('HOME', str(home_file))
    path, looked = mod._robot_config_file('camera', 'a.yaml')
    assert path is None and looked.endswith(os.path.join('camera', 'a.yaml'))


# ---- 규칙서 SPEC_v2 v2.3 Python(launch) 사본과 글자 그대로 같은지 ----
_SPEC_FN_SOURCES = {
    '_os_name': r'''def _os_name(paths=None):
    """os-release 의 NAME — 셸로 실행하지 않고 줄 단위로 읽는다(edie_hardware storage::OsName 과 같은 규칙)."""
    for path in (paths or _OS_RELEASE_PATHS):
        try:
            with open(path, encoding='utf-8', errors='replace') as f:
                for line in f:
                    if not line.startswith('NAME='):
                        continue
                    name = line[5:].rstrip('\n').rstrip('\r')
                    if len(name) >= 2 and name[0] == name[-1] and name[0] in ('"', "'"):
                        name = name[1:-1]
                    return name
            return ''
        except FileNotFoundError:
            continue          # 없을 때만 다음 파일로(os-release(5))
        except OSError:
            return ''         # 있는데 못 읽으면 모르는 OS 로
    return ''
''',
    '_state_root_mounted': r'''def _state_root_mounted():
    """저장 칩이 붙었나 — 빈 마운트 자리(루트 파일시스템)에 쓰지 않게."""
    return os.path.ismount(_SYSTEM_STATE_ROOT)
''',
    '_robot_config_dir': r'''def _robot_config_dir():
    """로봇별 설정 폴더 — edie_vision state_path.hpp 와 같은 규칙(EDIE_CONFIG_ROOT → edieOS+마운트 → /var/lib/edie/config, Ubuntu·그 밖 → ~/.config/edie)."""
    global _unknown_os_warned
    explicit = os.environ.get('EDIE_CONFIG_ROOT', '')
    if explicit:
        if not os.path.isabs(explicit):
            raise ValueError('EDIE_CONFIG_ROOT must be an absolute path')
        return explicit
    name = _os_name()
    if name == 'edieOS':
        return os.path.join(_SYSTEM_STATE_ROOT, 'config') if _state_root_mounted() else ''
    if name != 'Ubuntu' and not _unknown_os_warned:
        _unknown_os_warned = True
        launch_logging.get_logger('edie_state_dir').warning(
            f"unknown os-release NAME '{name}' - using home dirs")
    home = os.environ.get('HOME', '')
    return os.path.join(home, '.config', 'edie') if home else ''
''',
    '_robot_config_file': r'''def _robot_config_file(sub, name):
    """로봇 설정 폴더/<sub>/<name 의 파일 이름>. 폴더가 없으면 만든다. 파일이 있으면 경로, 없으면 (None, 찾아본 경로)."""
    base = _robot_config_dir()
    if not base:
        why = '/var/lib/edie not mounted' if _os_name() == 'edieOS' else 'HOME empty'   # EDIE_CONFIG_ROOT 가 있으면 여기 안 옴
        return None, f'(no robot config dir: {why})'
    folder = os.path.join(base, sub)
    try:
        os.makedirs(folder, exist_ok=True)
    except OSError:
        pass
    path = os.path.join(folder, os.path.basename(name))
    return (path, path) if os.path.isfile(path) else (None, path)
''',
}


def test_helpers_match_spec_copy(mod, monkeypatch):
    # 규칙서(SPEC_v2 v2.3) 사본과 같은 모양 — 다른 저장소 사본과 어긋나지 않게 글자 그대로 둔다.
    import inspect
    monkeypatch.undo()  # autouse 가 바꿔치기한 상수를 원래 값으로 돌려 놓는다
    assert mod._SYSTEM_STATE_ROOT == '/var/lib/edie'
    assert mod._OS_RELEASE_PATHS == ('/etc/os-release', '/usr/lib/os-release')
    assert mod._unknown_os_warned is False
    for name, expected in _SPEC_FN_SOURCES.items():
        assert inspect.getsource(getattr(mod, name)) == expected, name


def _make_robot_extrinsic(robot_dir):
    d = robot_dir / 'vins'
    d.mkdir(parents=True, exist_ok=True)
    (d / 'extrinsic.yaml').write_text('%YAML:1.0\n')
    return d / 'extrinsic.yaml'


def _node_params(mod, use_vision_calib, use_robot_extrinsic='true'):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        'config_file': CONFIG, 'vins_folder': os.path.join(SHARE, ''), 'log_level': 'info',
        'use_sim_time': 'false', 'use_vision_calib': use_vision_calib,
        'use_robot_extrinsic': use_robot_extrinsic})
    (node,) = mod._make_estimator(ctx)
    assert isinstance(node, Node)
    flat = {}
    for d in node._Node__parameters:  # launch_ros Node 는 parameters 를 공개 프로퍼티로 내주지 않는다
        for k, v in d.items():
            # 문자열 값은 launch_ros 가 YAML 문자열로 정규화해 TextSubstitution 에 담는다 → 다시 푼다.
            # bool 같은 값은 그대로 담긴다.
            flat[perform_substitutions(ctx, list(k))] = (
                v if isinstance(v, bool) else yaml.safe_load(perform_substitutions(ctx, list(v))))
    return flat


def test_node_gets_calib_path_and_original_config(mod, monkeypatch, tmp_path):
    # 연결부: 노드는 원본 설정 + 캘리브 경로를 받는다(사본·/tmp 없음).
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    p = _node_params(mod, 'true')
    assert p['camera_calib_file'] == str(d / 'pinhole_left_calib.yaml')
    assert p['config_file'] == CONFIG


def test_node_gets_empty_calib_when_disabled(mod, monkeypatch, tmp_path):
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    p = _node_params(mod, 'false')
    # 빈 문자열은 YAML 로 풀면 None — 어느 쪽이든 "경로 없음"
    assert p['camera_calib_file'] in ('', None)
    assert p['config_file'] == CONFIG


def test_node_marks_robot_calib_source(mod, monkeypatch, tmp_path, robot_home):
    # launch 는 파일이 있는지만 본다 — 내용이 틀렸어도 넘기고, 로봇 폴더 파일이라고 표시해 VINS 가 ERROR 로 남기게 한다.
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    d = robot_home / 'camera'
    d.mkdir(parents=True)
    (d / 'pinhole_left_calib.yaml').write_text('not: a calib\n')
    p = _node_params(mod, 'true')
    assert p['camera_calib_file'] == str(d / 'pinhole_left_calib.yaml')
    assert p['camera_calib_from_robot'] is True


def test_node_marks_image_default_calib_source(mod, monkeypatch, tmp_path, robot_home):
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    p = _node_params(mod, 'true')
    assert p['camera_calib_file'] == str(d / 'pinhole_left_calib.yaml')
    assert p['camera_calib_from_robot'] is False
    assert _node_params(mod, 'false')['camera_calib_from_robot'] is False


def test_node_gets_image_default_only_when_robot_chosen(mod, monkeypatch, tmp_path, robot_home):
    # PR #9 리뷰: 로봇 파일을 골랐을 때만 이미지 기본 파일(camera_v4l2.yaml 옆)을 두 번째 후보로 넘긴다.
    d = _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    p = _node_params(mod, 'true')  # 로봇 파일 없음 → 이미지 기본값이 곧 첫 후보
    assert p['camera_calib_file'] == str(d / 'pinhole_left_calib.yaml')
    assert p['camera_calib_default_file'] in ('', None)
    robot = _make_robot_calib(robot_home)
    p = _node_params(mod, 'true')
    assert p['camera_calib_file'] == str(robot)
    assert p['camera_calib_default_file'] == str(d / 'pinhole_left_calib.yaml')
    assert _node_params(mod, 'false')['camera_calib_default_file'] in ('', None)


def test_node_gets_no_default_when_image_file_missing(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt', make_calib=False)
    _use_opt(mod, monkeypatch, tmp_path)
    robot = _make_robot_calib(robot_home)
    p = _node_params(mod, 'true')
    assert p['camera_calib_file'] == str(robot)
    assert p['camera_calib_default_file'] in ('', None)


def test_node_passes_invalid_robot_extrinsic_through(mod, monkeypatch, tmp_path, robot_home):
    # 형식 검사는 VINS(C++) 몫 — 틀린 파일도 경로는 넘기고, VINS 가 ERROR 후 config 값으로 간다.
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    d = robot_home / 'vins'
    d.mkdir(parents=True)
    (d / 'extrinsic.yaml').write_text('garbage')
    assert _node_params(mod, 'true')['extrinsic_file'] == str(d / 'extrinsic.yaml')


def test_node_gets_robot_extrinsic(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    ex = _make_robot_extrinsic(robot_home)
    p = _node_params(mod, 'true')
    assert p['extrinsic_file'] == str(ex)
    assert p['config_file'] == CONFIG  # 본체는 그대로, 덮어쓰기는 VINS(C++)가 한다


def test_node_gets_empty_extrinsic_when_missing(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    p = _node_params(mod, 'true')
    assert p['extrinsic_file'] in ('', None)
    assert (robot_home / 'vins').is_dir()  # 빈 자리만 만든다
    assert list((robot_home / 'vins').iterdir()) == []


def test_node_gets_empty_extrinsic_when_disabled(mod, monkeypatch, tmp_path, robot_home):
    _make_vision(tmp_path / 'opt')
    _use_opt(mod, monkeypatch, tmp_path)
    _make_robot_extrinsic(robot_home)
    p = _node_params(mod, 'true', use_robot_extrinsic='false')
    assert p['extrinsic_file'] in ('', None)


def test_no_tmp_copy_code_left(mod):
    # C안(사용자 10-14): 설정 사본을 /tmp 에 만들던 코드는 없어야 한다.
    assert not hasattr(mod, '_write_patched_copy')
    assert not hasattr(mod, '_vision_calibrated_config')
