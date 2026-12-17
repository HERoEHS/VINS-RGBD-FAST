#!/usr/bin/env python3
# [SW1-1837] edie 라이브 VIO 실행 launch — 실 로봇에서 vins_estimator만 헤드리스로 띄운다.
#   gate1_klt.launch.py와 달리 rqt/bag 자동실행 없음 → SSH 헤드리스 라이브 테스트 친화.
#   config_file/vins_folder 기본값은 파일마다 /opt/edie 우선, 없으면 패키지 share(설치본) — 소스 체크아웃이
#   없는 로봇에서도 그대로 뜬다(SW1-1948, SW1-1959).
#   시각화가 필요하면 별도 쉘에서 rviz2 직접 실행 (bag 재생 시: rviz2 --ros-args -p use_sim_time:=true).
#
# 사용 예:
#   ros2 launch vins_estimator edie_vslam.launch.py   # 헤드리스 라이브 (기본 = /opt 또는 share 설정)
#   ros2 launch vins_estimator edie_vslam.launch.py config_file:=<다른 yaml>
#   ※ 게이팅 on/off는 config(vio_edie.yaml)의 use_wheel_vel_gate로 토글 후 재실행.
#   [SW1-1962] 카메라 fx·fy·cx·cy 는 VINS 가 시작할 때 edie_vision 캘리브(정류 P)에서 직접 읽는다 — 이 launch 는
#   그 파일 경로(camera_calib_file)만 넘긴다. 로봇별 캘리브를 바꾸면 재시작만으로 반영된다.
#   끄려면 use_vision_calib:=false (vio_edie.yaml 값 그대로).
#   [SW1-1959] 로봇별 캘리브는 로봇 설정 폴더(EDIE_CONFIG_ROOT → edieOS+마운트면 /var/lib/edie/config → 그 밖 ~/.config/edie)에서 먼저 찾는다:
#   camera/<calibration_file>(카메라 내부 값), vins/extrinsic.yaml(카메라–IMU 외부값 → extrinsic_file).
#   없으면 이미지 기본값 + ERROR 로그. 외부값 덮어쓰기를 끄려면 use_robot_extrinsic:=false.
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
import yaml
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 설정 파일 경로: 파일마다 1순위 /opt/edie/current/share/<pkg>/<rel>(그 파일이 있을 때만),
# 없으면 개발 워크스페이스 ament share, 둘 다 없으면 1순위 후보(SW1-1959).
# edie_vision config_path.hpp·edie_hazard_filter config_path.py·edie_localization launch 의
# _share_file 과 같은 규칙 — 같이 바꾼다(이 저장소의 두 launch 사본은
# test_installed_config.py 가 동일성까지 확인).
_OPT_SHARE_ROOT = '/opt/edie/current/share'


def _share_file(package, rel):
    opt_path = os.path.join(_OPT_SHARE_ROOT, package, rel)
    if os.path.exists(opt_path):
        return opt_path
    try:
        dev_path = os.path.join(get_package_share_directory(package), rel)
        if os.path.exists(dev_path):
            return dev_path
    # ament 에 패키지가 없음·색인 경로 없음(상품 이미지 등)
    except (PackageNotFoundError, ValueError, OSError):
        pass
    return opt_path


# vio_edie.yaml 의 패키지 share 안 상대 경로. vins_folder 는 이 파일을 고른 쪽의 루트(끝 '/' 포함).
_CONFIG_REL = os.path.join('config', 'elp_stereo_edie', 'vio_edie.yaml')


def _vins_root_of(config_path):
    # <루트>/<_CONFIG_REL> → <루트>/ (코드가 vins_folder + "config/..." 로 이어붙임).
    # _CONFIG_REL 깊이만큼 올라가므로 상대 경로가 바뀌어도 루트가 어긋나지 않는다.
    root = config_path
    for _ in _CONFIG_REL.split(os.sep):
        root = os.path.dirname(root)
    return os.path.join(root, '')


# ---- [SW1-1959] 로봇 설정 폴더 — 이미지 업데이트(/opt/edie/current 교체)에도 남는 로봇별 캘리브 자리 ----
# 공통 규칙서: bag/analysis/robot_calib_config_20261018/SPEC_v2_20261217.md. 아래 두 함수는 edie_vision·edie_localization·
# edie9 launch 사본과 같은 모양이다 — 바꿀 때 같이 고친다.
# 판단: EDIE_CONFIG_ROOT → os-release edieOS+마운트 → 홈. 실행 계정(uid)은 보지 않는다 (12-17 사용자 결정 C). 세 파일 같은 모양 — 규칙서 SPEC_v2 v2.3.
_SYSTEM_STATE_ROOT = '/var/lib/edie'
_OS_RELEASE_PATHS = ('/etc/os-release', '/usr/lib/os-release')
_unknown_os_warned = False


def _os_name(paths=None):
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


def _state_root_mounted():
    """저장 칩이 붙었나 — 빈 마운트 자리(루트 파일시스템)에 쓰지 않게."""
    return os.path.ismount(_SYSTEM_STATE_ROOT)


def _robot_config_dir():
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


def _robot_config_file(sub, name):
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


def _log():
    return launch_logging.get_logger('edie_vslam')


# ---- [SW1-1962] edie_vision 캘리브 경로 → VINS camera_calib_file ----
# 캘리브 파일은 edie_vision 이 영상을 펼 때와 똑같이 찾는다: camera_v4l2.yaml 을 /opt 우선으로 찾고,
# 그 옆의 left.calibration_file(gstreamer_utils.hpp LoadCameraConfig). 그래야 vision 이 편 값과 어긋나지 않는다.
# 값 읽기·검사는 VINS(C++ pinhole_calib_override)가 한다 — 못 읽으면 vio_edie.yaml 값 + WARN.
# [SW1-1959] 그 이름의 파일을 로봇 설정 폴더 camera/ 에서 먼저 찾는다(vision 도 같은 순서) — camera_v4l2.yaml 본체는
# 공통 설정이라 옮기지 않고, 이름·use_undistort 만 거기서 읽는다.
# 같은 찾기 규칙이 bringup_robot.launch.py·edie_mind.launch.py 에도 있다 — 바꿀 때 세 곳을 같이 고친다.
_VISION_CAMERA_REL = os.path.join('config', 'gstreamer', 'camera_v4l2.yaml')


def _vision_calib_choice():
    """(쓸 캘리브 경로, 못 쓰는 이유, 이미지 기본 파일). 로봇 camera/ 파일을 골랐을 때만 세 번째가 차 있다 —
    VINS 가 로봇 파일을 못 쓰면 vio_edie.yaml 보다 먼저 이것으로 물러선다(vision·도킹·probe 와 같은 순서, PR #9 리뷰).
    이미지 기본 파일이 없으면 세 번째도 ''."""
    camera_yaml = _share_file('edie_vision', _VISION_CAMERA_REL)
    try:
        with open(camera_yaml) as f:
            left = yaml.safe_load(f)['left']
        if left['use_undistort'] is not True:
            # 정류 안 한 원본 영상이면 P 가 아니라 K+D 를 써야 해서 넘기지 않는다.
            return None, f'{camera_yaml}: left.use_undistort={left["use_undistort"]} (not rectified)', ''
        calib_name = left['calibration_file']
        calib_yaml = os.path.join(os.path.dirname(camera_yaml), calib_name)
    except (OSError, KeyError, TypeError, yaml.YAMLError) as e:
        return None, f'{camera_yaml}: {e}', ''
    robot_path, looked = _robot_config_file('camera', calib_name)
    if robot_path is not None:
        _log().info(f'robot calib: {robot_path}')
        return robot_path, None, (calib_yaml if os.path.isfile(calib_yaml) else '')
    if not os.path.isfile(calib_yaml):
        return None, f'{calib_yaml}: not found (robot: {looked})', ''
    # 남의 값을 로봇 폴더에 복사해 넣지 않는다 — "이 로봇 캘리브"인 척하게 된다(규칙서).
    _log().error(f'robot calib not found ({looked}) - using image default {calib_yaml} '
                 "(not this robot's calibration)")
    return calib_yaml, None, ''


def _vision_calib_file():
    """edie_vision 정류 왼쪽 캘리브 파일 경로(로봇 camera/ 먼저). 쓸 수 없으면 (None, 이유)."""
    path, why, _ = _vision_calib_choice()
    return path, why


def _from_robot_folder(path, sub):
    """path 가 로봇 설정 폴더/<sub>/ 안 파일인가 — VINS 가 그 파일이 틀렸을 때 ERROR 로 남기게 알려 준다."""
    base = _robot_config_dir()
    return bool(base) and os.path.dirname(path) == os.path.join(base, sub)


def _vins_extrinsic_file(config_file):
    """로봇 vins/extrinsic.yaml 경로. 없으면 '' — VINS 는 config_file 의 extrinsicRotation·Translation·td 그대로."""
    path, looked = _robot_config_file('vins', 'extrinsic.yaml')
    if path is not None:
        _log().info(f'robot calib: {path}')
        return path
    _log().error(f'robot calib not found ({looked}) - VINS extrinsic using image default {config_file} '
                 "(not this robot's calibration)")
    return ''


def _make_estimator(context):
    calib_file = ''
    calib_from_robot = False
    calib_default_file = ''
    if LaunchConfiguration('use_vision_calib').perform(context).lower() == 'true':
        path, why, calib_default_file = _vision_calib_choice()
        if path is None:
            # 로봇 터미널에서 한글이 깨져 로그는 영어로 남긴다.
            _log().warning(f'edie_vision calib not usable - VINS uses config_file camera values: {why}')
        else:
            calib_file = path
            calib_from_robot = _from_robot_folder(path, 'camera')
            _log().info(f'camera_calib_file = {path}')
    extrinsic_file = ''
    if LaunchConfiguration('use_robot_extrinsic').perform(context).lower() == 'true':
        extrinsic_file = _vins_extrinsic_file(LaunchConfiguration('config_file').perform(context))
    return [Node(
        package='vins_estimator',
        executable='vins_estimator_node',
        name='vins_estimator',
        output='screen',
        # emulate_tty: stdout을 TTY로 위장 → printf/std::cout 가 풀버퍼링 안 되고 실시간 출력
        #   (RCLCPP_INFO/WARN 는 output='screen'만으로도 보이지만, estimator.cpp의 printf/cout는 이게 있어야 보임)
        emulate_tty=True,
        # --log-level 로 RCLCPP 로그 레벨 조절 (기본 info; 'debug' 주면 RCLCPP_DEBUG 까지 표시)
        arguments=['--ros-args', '--log-level',
                   ['vins_estimator:=', LaunchConfiguration('log_level')]],
        parameters=[{
            'config_file': LaunchConfiguration('config_file'),
            'vins_folder': LaunchConfiguration('vins_folder'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            # 비면 config_file 의 카메라 값 그대로(C++ 쪽 규칙).
            'camera_calib_file': calib_file,
            # [SW1-1959] 로봇 폴더 파일이면 VINS 가 그 파일이 틀렸을 때 ERROR "robot calib invalid" 로 남긴다.
            'camera_calib_from_robot': calib_from_robot,
            # 로봇 파일을 골랐을 때만 차 있다 — 로봇 파일이 틀리면 VINS 가 이것을 먼저 쓰고, 이것도 틀리면 config_file 값.
            'camera_calib_default_file': calib_default_file,
            # [SW1-1959] 비면 config_file 의 외부값 그대로. 있으면 VINS 가 config_file 을 다 읽은 뒤 RIC·TIC(·td)를 덮는다.
            'extrinsic_file': extrinsic_file,
        }],
    )]


def generate_launch_description():
    # [SW1-1948] 기본 경로는 패키지 share(설치본) 기준. 예전 기본값은 ~/ros2_ws/src/edie9/... 소스 트리라
    # 설치본만 있는 로봇(/opt/edie, root 계정)에서 파일을 못 열어 기동 즉시 abort 했다.
    # share/vins_estimator/config 는 CMake 가 저장소 루트 config/ 를 통째로 설치한 것이고, PC 는 --symlink-install 이라
    # 소스 yaml 을 고치면 그대로 반영된다. 끝에 '/' 필수 — 코드가 vins_folder + "config/..." 로 이어붙인다.
    # [SW1-1959] 그 위에 파일마다 /opt/edie 우선 — /opt/edie/current/share/vins_estimator/ 에 그 파일이 있으면 그것.
    config_default = _share_file('vins_estimator', _CONFIG_REL)
    vins_root_default = _vins_root_of(config_default)

    args = [
        DeclareLaunchArgument(
            'config_file', default_value=config_default,
            description='vio_edie.yaml 절대 경로 (estimator가 cv::FileStorage로 읽음)'),
        DeclareLaunchArgument(
            'vins_folder', default_value=vins_root_default,
            description="config/ 를 품은 루트 경로 (끝에 '/' 포함). 기본 = 기본 config_file 쪽 루트 "
                        "(/opt/edie 에 그 파일이 있으면 /opt, 없으면 패키지 share)"),
        DeclareLaunchArgument(
            'log_level', default_value='info', #'debug',
            description='vins_estimator RCLCPP 로그 레벨 (debug/info/warn/error)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description="bag 재생 시 true (ros2 bag play --clock 과 짝). "
                        "라이브 실행은 false 유지. 필수 — 안 주면 TF lookup이 wall time 으로 가 buffer miss."),
        DeclareLaunchArgument(
            'use_vision_calib', default_value='true',
            description='true: VINS 가 카메라 fx·fy·cx·cy 를 edie_vision 캘리브(정류 P, /opt 우선)에서 직접 '
                        '읽는다. false: config_file 값 그대로 (SW1-1962). 캘리브 파일은 로봇 설정 폴더 camera/ 먼저 (SW1-1959)'),
        DeclareLaunchArgument(
            'use_robot_extrinsic', default_value='true',
            description='true: 로봇 설정 폴더 vins/extrinsic.yaml 이 있으면 카메라–IMU 외부값(·td)을 그 값으로 덮는다. '
                        'false: config_file 값 그대로 (SW1-1959)'),
    ]

    return LaunchDescription(args + [OpaqueFunction(function=_make_estimator)])
