# EDIE VIO — 게이트① (KLT 추적 생존율) launch

VIO Phase 1 (Linear SW1-1828)의 GO/NO-GO 게이트①을 위한 실행 파일.
55° 상향 틸트 scene에서 KLT 특징 추적이 충분히 살아남는지 정성 확인한다.

## 사전 준비

1. 빌드: `colcon build --packages-select vins_estimator camera_model pose_graph`
2. 환경: `source install/setup.bash`
3. **녹화 bag**: 아래 토픽이 들어 있어야 한다 (config `vio_edie.yaml` 기준).

| 토픽 | 타입 | 비고 |
|------|------|------|
| `/edie/sensors/camera/left/image_gray` | sensor_msgs/Image (mono8) | 필수 |
| `/edie/sensors/camera/left/depth` | sensor_msgs/Image | 필수. image와 **±3ms 이내** 동기 |
| `/edie/sensor/offset_imu` | sensor_msgs/Imu | 필수, ~200Hz+ |

> ⚠️ depth가 없으면 estimator의 추적 스레드가 color+depth 페어를 기다리며
> 멈춰 KLT가 한 프레임도 처리되지 않는다(`estimator_nodelet.cpp` L183).

## 실행

```bash
# 노드 + 뷰어만 (bag은 다른 터미널에서 play)
ros2 launch vins_estimator gate1_klt.launch.py

# bag 자동 재생까지
ros2 launch vins_estimator gate1_klt.launch.py bag:=/path/to/rosbag2_dir rate:=1.0
```

추적 결과는 `rqt_image_view`(`/vins_estimator/feature_img`)로 표시된다.

## 인자

| 인자 | 기본값 | 설명 |
|------|--------|------|
| `config_file` | `/opt/edie/current/share/vins_estimator/config/elp_stereo_edie/vio_edie.yaml` (그 파일이 있을 때), 없으면 `<share>/vins_estimator/config/elp_stereo_edie/vio_edie.yaml` | estimator config 절대경로. 파일마다 **/opt/edie 우선 → 패키지 share**(설치본) — 소스 트리가 없는 로봇·상품 Yocto 에서도 뜬다 (SW1-1948, SW1-1959) |
| `vins_folder` | **기본** `config_file` 의 루트(`.../vins_estimator/`, 끝 `/`) — `config_file:=` 로 다른 파일을 넘겨도 따라가지 않으니 필요하면 같이 넘긴다 | 코드가 `config/` 를 이어붙임(fisheye mask, `fisheye: 0` 이면 안 씀) |
| `use_vision_calib` | `true` | **edie_vslam.launch.py 만.** edie_vision 캘리브 파일 경로를 VINS 파라미터 `camera_calib_file` 로 넘기고, VINS 가 시작할 때 그 파일의 정류 P 에서 `fx·fy·cx·cy` 를 **직접** 읽는다(사본·`/tmp` 파일 없음). 캘리브는 vision 과 같은 규칙으로 찾는다 — 로봇 설정 폴더 `camera/<left.calibration_file>` 먼저, 없으면 `camera_v4l2.yaml`(`/opt/edie` 우선) 옆 `left.calibration_file`(아래 "로봇별 캘리브 찾는 순서"). 로봇별 캘리브를 바꾸면 재시작만으로 반영. `left.use_undistort` 가 true 가 아니거나 캘리브를 못 읽으면 `vio_edie.yaml` 값 + WARN. `false` 면 끔. ⚠️ **bag 재생**은 녹화한 로봇이 아니라 이 PC 의 캘리브가 들어가므로, 다른 로봇 bag 이면 `use_vision_calib:=false` 또는 그 로봇 캘리브를 쓴다 (SW1-1962) |
| `use_robot_extrinsic` | `true` | **edie_vslam.launch.py 만.** 로봇 설정 폴더의 `vins/extrinsic.yaml` 이 있으면 그 경로를 VINS 파라미터 `extrinsic_file` 로 넘긴다 — VINS 가 `config_file` 을 다 읽은 뒤 `extrinsicRotation`·`extrinsicTranslation`(·`td`)는 그 파일 값을 대신 쓴다(메모리에서만 — 두 파일 모두 디스크에서는 안 바뀐다). 없으면 `''` + ERROR 로그(이미지 기본값 = `vio_edie.yaml` 값). `false` 면 끔 (SW1-1959) |
| `bag` | (빈값) | 주면 `ros2 bag play` 자동 실행 |
| `rate` | `1.0` | bag 재생 배속 |
| `rqt` | `true` | rqt_image_view 자동 실행 |

> 설정 원본은 저장소 루트 `config/` 이고 CMake 가 통째로 `share/vins_estimator/config` 에 설치한다.
> `/opt/edie/current/share/vins_estimator/` 는 edie_common `install_edie_share.sh`(기본 대상에 vins_estimator 포함)가 설치본을 복사해 채운다 — 규칙은 edie_vision·edie_localization launch 의 `_share_file` 과 같다(SW1-1959). 카메라 내부 값은 VINS 가 edie_vision 캘리브에서 직접 읽는다(`edie_vslam.launch.py` 의 `use_vision_calib`, SW1-1962) — vio_edie.yaml 의 `projection_parameters` 는 `use_vision_calib:=false`·`gate1_klt.launch.py`(bag 재생)일 때만 쓰인다.
> PC 는 `colcon build --symlink-install` 이라 소스 yaml 을 고치면 재빌드 없이 반영된다(복사 설치본은 재빌드 필요 — 그 기계에 `/opt/edie/current/share/vins_estimator` 사본이 있으면 그 사본이 먼저 쓰이므로 `install_edie_share.sh` 도 다시 돌린다).
> ⚠️ 이 변경을 pull 한 symlink 워크스페이스는 **vins_estimator 를 한 번 재빌드해야** share/config 가 채워진다 — 재빌드 전에는
> launch 기본값이 빈 폴더를 가리켜 "설정 파일을 열 수 없음" 으로 즉시 exit 1 한다.
> 설정 파일을 못 열면 estimator 는 FATAL 로그 뒤 exit 1 로 바로 끝난다(예전엔 값 0 으로 가다 abort).

> 같은 캘리브 읽기 함수(`_share_file` 와 캘리브 찾기 — VINS 는 `_vision_calib_file`)가 bringup `bringup_robot.launch.py`·mind `edie_mind.launch.py`·VINS `edie_vslam.launch.py` 세 곳에 있다(저장소가 달라 공유 불가) — 규칙을 바꿀 때 **세 사본을 같이 고친다**.

## 로봇별 캘리브 찾는 순서 (edie_vslam.launch.py) — #SW1-1959

`/opt/edie/current` 는 이미지 업데이트 때 통째로 바뀐다. 그래서 로봇마다 다른 캘리브는 업데이트에도 남는 **로봇 설정 폴더**에 둔다.

| 조건 | 로봇 설정 폴더 |
|---|---|
| 환경변수 `EDIE_CONFIG_ROOT` 가 있음 | 그 값(절대 경로만 — Yocto 이미지 runtime.sh 가 서비스에 넣는다) |
| 없고, `/etc/os-release` NAME 이 `edieOS` 이고 `/var/lib/edie` 가 마운트 지점임 | `/var/lib/edie/config` |
| 없고, `edieOS` 인데 `/var/lib/edie` 가 마운트 지점이 아님 | 없음(비움 — 홈으로 가지 않음) |
| 그 밖(Ubuntu 등) | `~/.config/edie` (HOME 이 비면 로봇 폴더 없음) |

실행 계정(root·uid)은 보지 않는다(edie_vision `state_path.hpp` 와 같은 규칙, 2026-12-17 사용자 결정 C).

| 무엇 | 1순위 (로봇 설정 폴더) | 없을 때 (이미지 기본값) | VINS 파라미터 |
|---|---|---|---|
| 카메라 내부 값(정류 P) | `camera/<left.calibration_file>` | `camera_v4l2.yaml`(`/opt` 우선) 옆의 같은 이름 파일 | `camera_calib_file` |
| 카메라–IMU 외부값(·td) | `vins/extrinsic.yaml` | `config_file`(`vio_edie.yaml`)의 `extrinsicRotation`·`extrinsicTranslation`·`td` | `extrinsic_file` (없으면 `''`) |

- `vio_edie.yaml` 의 기본 외부값은 **URDF 설계값**이다(2026-11-13, #SW1-1966 — 광축 수평 위 35°, 좌우·기울기 0). 어느 로봇에서 잰 값이 아니며, 로봇에서 잰 값(Kalibr 등)은 `vins/extrinsic.yaml` 에만 둔다. 그 전 기본값은 옛 카메라 한 대의 부정확한 보정(설계값에서 5.6°·2.9 cm)이었다 — 숫자는 `vio_edie.yaml` 주석에 남겼다. 기본 `td`(12.66 ms)는 옛 카메라 값 그대로이고, 새 롤링셔터 카메라(약 35 ms)는 로봇 파일의 `td` 로 준다. 도킹(`edie_station_docking`)은 이 기본값을 **빌드 때** 뽑아 가므로 값이 바뀌면 도킹도 다시 빌드해야 한다.
- 파일 **이름**(`left.calibration_file`)과 `use_undistort` 는 지금처럼 `camera_v4l2.yaml`(/opt 우선)에서 읽는다 — 본체는 옮기지 않는다.
- 로봇 파일을 쓰면 INFO `robot calib: <경로>`, 없어서 이미지 기본값을 쓰면 기동 때 ERROR `robot calib not found (<찾아본 경로>) - ... (not this robot's calibration)` 한 번. 시작은 거부하지 않는다.
- 폴더(`camera/`·`vins/`)가 없으면 **빈 폴더만** 만든다. 기본값을 복사해 넣지 않는다(남의 값이 "이 로봇 캘리브"인 척하게 됨).
- `vins/extrinsic.yaml` 은 **읽기만** 한다 — VINS·도킹 누구도 이 파일에 쓰지 않고, 이미지 업데이트로 `vio_edie.yaml` 이 바뀌어도 그대로 남는다(사람이 캘리브를 채택할 때만 바꾼다).
- `vins/extrinsic.yaml` 형식 — `vio_edie.yaml` 과 같은 OpenCV FileStorage:

```yaml
%YAML:1.0
robot_id: "edie-127b"      # 로그에만 찍는다
source: "urdf"             # urdf | kalibr (로그에만)
calibrated_at: "2026-10-18"
extrinsicRotation: !!opencv-matrix   # R_imu_cam
   rows: 3
   cols: 3
   dt: d
   data: [ ... 9개 ... ]
extrinsicTranslation: !!opencv-matrix  # t_imu_cam [m]
   rows: 3
   cols: 1
   dt: d
   data: [ ... 3개 ... ]
td: 0.0126   # (선택) 없으면 vio_edie.yaml 값
```

- VINS 검사(`src/utility/extrinsic_override.cpp`): 두 행렬이 다 있고 크기가 3x3·3x1, 값이 유한, 회전이 직교(det≈1, RᵀR≈I, 허용 1e-3)여야 쓴다. 하나라도 틀리면 **파일 전체를 버리고** ERROR `robot extrinsic invalid (<경로>: <이유>) - using config_file values` 뒤 `vio_edie.yaml` 값으로 계속 간다(죽지 않음). `td` 는 있을 때만 대신 쓴다.
- 로봇 카메라 캘리브 검사는 edie_vision(`robot_calib_yaml.hpp` CheckCalibrationData)과 같다: `camera_matrix` 9개·`distortion_coefficients`(cols 포함) 비지 않음·`rectification_matrix` 9개·`projection_matrix` 12개, K·P 의 fx·fy 가 양수이고 유한. vision 이 버리는 파일은 VINS 도 버린다.
- 해상도(`image_width`·`image_height`)가 `vio_edie.yaml` 과 다른 캘리브는 **VINS 만** 버린다(ERROR `robot calib invalid ... calib resolution ...`) — vision·도킹·depth probe 는 해상도를 보지 않으니, 해상도가 틀린 로봇 파일은 그쪽에서는 그대로 쓰인다.
- K·D·R·P **값 전부**가 유한해야 한다(NaN cx·cy 도 거부) — vision·도킹·depth probe·launch 도 같은 기준이다.
- launch 는 로봇 파일이 **있는지만** 본다. 내용 검사는 VINS 가 한다. 로봇 `camera/` 파일을 고르면 launch 가 `camera_calib_from_robot:=true` 와 이미지 기본 파일(`camera_v4l2.yaml` 옆 같은 이름, `camera_calib_default_file`)을 함께 넘기고, VINS 는 vision·도킹·probe 와 같은 순서로 물러선다:
  1. 로봇 파일 — 못 읽거나 카메라 모델로 못 쓰면(해상도 다름 등) ERROR `robot calib invalid (<경로>: <이유>) - using image default <기본 파일>`
  2. 이미지 기본 파일 — 이것도 못 쓰면 WARN `camera calib not applied (...) - using config_file values` (기본 파일이 없으면 1번 ERROR 가 `- using config_file values` 로 끝남)
  3. `vio_edie.yaml` 의 `projection_parameters`
  로봇 파일이 없어 처음부터 이미지 기본 파일을 고른 경우는 두 번째 후보가 없다 — 틀리면 예전처럼 WARN `camera calib not applied` 후 `vio_edie.yaml` 값.
- 첫 줄 `%YAML:1.0` 은 **필수**다 — 빠지면 OpenCV 가 파일을 못 열어 ERROR `robot extrinsic invalid` 후 `vio_edie.yaml` 값으로 간다.
- ⚠️ `pose_graph`(루프 클로저, `loop_closure: 1`)는 아직 `config_file` 의 외부값을 직접 읽는다(`pose_graph_nodelet.cpp`) — 로봇 `extrinsic.yaml` 을 보지 않는다. edie launch 는 pose_graph 를 띄우지 않지만, 켤 때는 같은 덮어쓰기를 넣어야 한다.
- `estimate_extrinsic: 1`(지금 설정)이면 로봇 값이 온라인 미세조정의 시작값이 된다. `2` 면 VINS 가 회전을 움직임에서 처음부터 다시 구하므로 로봇 회전은 보정 전 시작값으로만 쓰인다(WARN 한 번, 모드는 그대로).
- ⚠️ **bag 재생**: `gate1_klt.launch.py` 는 로봇 설정 폴더를 보지 않는다(`vio_edie.yaml` 값 그대로, 이번에 손대지 않음). 다른 로봇의 bag 을 그 로봇 외부값으로 돌리려면 노드를 직접 띄우며 파라미터로 넘긴다:
  `ros2 run vins_estimator vins_estimator_node --ros-args -p config_file:=<vio_edie.yaml> -p vins_folder:=<루트>/ -p use_sim_time:=true -p extrinsic_file:=<그 로봇 extrinsic.yaml>` (카메라 내부 값은 `-p camera_calib_file:=<그 로봇 pinhole_left_calib.yaml>`).
  `edie_vslam.launch.py` 로 재생하면 녹화한 로봇이 아니라 **이 PC** 의 로봇 설정 폴더(`~/.config/edie`) 값이 들어간다 — 비어 있으면 이미지 기본값 + ERROR 로그.

## 기록 폴더 (외부값 파일·궤적 CSV) — #SW1-1959

`vio_edie.yaml` 의 `output_path` 는 이제 비어 있다(`""`). VINS 가 시작할 때 아래 순서로 폴더를 정하고 만든다(`src/utility/output_dir.h`):

| 순서 | 조건 | 폴더 | 궤적 CSV |
|---|---|---|---|
| ① | 환경변수 `EDIE_VINS_OUTPUT_DIR` 가 있음 | 그 값 | 씀 |
| ② | yaml `output_path` 가 비어 있지 않음 | 그 값 | 씀 |
| ③ | 환경변수 `EDIE_DATA_ROOT` 가 있음(절대 경로) | `<EDIE_DATA_ROOT>/logs/vins` | 안 씀 |
| ④ | os 이름이 `edieOS` 이고 `/var/lib/edie` 가 마운트 지점 | `/var/lib/edie/data/logs/vins` | 안 씀 |
| ⑤ | 그 밖(Ubuntu·모르는 이름) | `~/.edie/logs/vins` | 안 씀 |
| ⑥ | 폴더를 정할 수 없음(`EDIE_DATA_ROOT` 상대 경로·`edieOS` 인데 마운트 아님·HOME 없음) | 기록 안 함 | 안 씀 |

- 실행 계정(uid)은 보지 않는다(2026-12-17 edieOS 서비스 계정 root → edie). `edieOS` 인데 마운트 지점이 아니면 홈으로 물러서지 않고 기록을 끈다.
- **외부값 파일**(`extrinsic_parameter.txt`, `estimate_extrinsic: 1`)은 폴더가 있으면 **10 s 에 한 번**만 다시 쓴다(예전엔 발행 프레임마다 — eMMC 마모).
- **궤적 CSV**(`vins_result_no_loop.csv`)는 발행 프레임마다 한 줄씩 끝없이 붙어 시간당 수 MB 가 쌓인다. 기본 데이터 폴더(재부팅해도 남음)를 채우지 않게, 폴더를 **직접 적었을 때(①·②)만** 쓴다. `EDIE_DATA_ROOT`(③)는 서비스가 늘 받으므로 명시로 보지 않는다. 평가·bag 재생에서 필요하면 `EDIE_VINS_OUTPUT_DIR=/tmp/vins_edie_output` 처럼 주면 된다.

- 사람이 적은 경로(①·②)는 **마지막 폴더 하나만** 만든다. 부모가 없으면 경고 한 번 뒤 기록을 끈다(옛 yaml 의 `/tmp/vins_edie_output` 이 edieOS 루트에 `/tmp` 를 새로 만들어 CSV 를 쌓지 않게).
- Ubuntu 개발 로봇: 외부값 파일은 이제 `~/.edie/logs/vins` 에 쌓이고 궤적 CSV 는 기본으로 꺼진다. 평가에 CSV 가 필요하면 `export EDIE_VINS_OUTPUT_DIR=/tmp/vins_edie_output` 처럼 폴더를 지정하고(부모가 있어야 함) 실행한다.

- 폴더를 만들거나 쓸 수 없으면(또는 정할 수 없으면 사유를 찍고) `VINS output dir unusable` 경고를 **한 번** 남기고 두 파일 모두 끈다. 예전엔 edieOS 에 없는 `/tmp/vins_edie_output` 에 매 프레임 쓰려다 OpenCV `Can't open file` ERROR 가 초당 여러 번 찍혔다(2026-10-18 .127 실측).
- `pose_graph_save_path` 는 그대로다 — edie launch 는 pose_graph 노드를 띄우지 않는다(`loop_closure: 0`).

## 게이트① 판정 기준

- 코너 수가 `max_cnt`(150) 근접
- 프레임 간 KLT 추적 생존율 양호, 화면 분포 고름(한 곳 몰림 X)
- 밋밋한 흰 벽/천장·반복 패턴 구간에서 추적 유지 여부 확인
- NO-GO 시 VIW-Fusion/VINS-RGBD 방향 자체 재검토
