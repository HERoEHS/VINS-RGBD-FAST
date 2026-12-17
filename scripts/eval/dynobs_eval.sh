#!/bin/bash
# [SW1-1837] 정지+동적 장애물 실험 — 재생 3run + 무운동 기준 평가 원버튼
# 사용: bash scripts/eval/dynobs_eval.sh <bag이름>  (~/ros2_ws/bag/<이름> 폴더)
# 산출: ~/ros2_ws/bag/<이름>_r{1..3}.tum + 판정 리포트(stdout), est 로그는 /tmp/dynobs_<이름>/
# 프로토콜·판정 기준: scratchpad/dynobs_protocol.md
set -u
NAME=${1:?사용법: dynobs_eval.sh <bag이름>}
BAG=~/ros2_ws/bag/$NAME
[ -d "$BAG" ] || { echo "bag 없음: $BAG"; exit 1; }
export ROS_DOMAIN_ID=77
# ROS setup 스크립트는 set -u와 비호환(AMENT_TRACE_SETUP_FILES 등 미설정 변수 참조) → source 구간만 -u 해제
set +u
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
set -u
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CFG_SRC=$SRC/config/elp_stereo_edie/vio_edie.yaml
LOG=/tmp/dynobs_$NAME
mkdir -p "$LOG"
export VINS_BG_LOG=1
# [SW1-2155] 공용 소스 yaml 은 건드리지 않고 이 평가용 사본만 고쳐 config_file 로 넘긴다(재생 중 hf TF 끄기·카메라 자세 켜기).
#   까닭: 소스 yaml 을 고치면 그 사이 다른 세션이 켠 VINS 가 바뀐 값을 물려받고, 강제 종료면 원복도 안 된다.
#   또 launch 는 /opt·설치본 share 의 yaml 을 읽으므로, 이 체크아웃의 yaml 을 고쳐도 스위치가 안 먹을 수 있다(critic 1차).
CFG=$LOG/vio_eval.yaml
cp "$CFG_SRC" "$CFG"
# 키가 없으면 sed 가 아무 일도 안 해 조용히 0줄을 기록하므로 먼저 확인하고 멈춘다.
grep -q '^publish_camera_pose:' "$CFG" || { echo "publish_camera_pose 키 없음: $CFG_SRC — 새 VINS 설정이 필요"; exit 1; }
sed -i "s/^publish_hf_body_tf: ./publish_hf_body_tf: 0/" "$CFG"
sed -i "s/^publish_camera_pose: ./publish_camera_pose: 1/" "$CFG"
EXTR=$LOG/extrinsic_used.yaml   # 이 실행의 VINS 가 실제로 쓴 카메라-IMU 외부값(평가 환산에 쓴다)
rm -f "$EXTR"

run_one() {
  local OUT=~/ros2_ws/bag/${NAME}_$1.tum
  local ELOG=$LOG/est_$1.log
  rm -f "$OUT"
  ros2 launch vins_estimator edie_vslam.launch.py use_sim_time:=true log_level:=info config_file:="$CFG" > "$ELOG" 2>&1 &
  local EST=$!
  # 실제로 읽힌 값 확인 — 이 줄이 없으면 옛 실행 파일(스위치 모름)이거나 다른 설정을 읽은 것: 0줄 기록 전에 멈춘다.
  local ok=0
  for _ in $(seq 1 30); do
    grep -q "publish_camera_pose: 1" "$ELOG" && { ok=1; break; }
    sleep 0.5
  done
  if [ "$ok" != "1" ]; then
    echo "[$1] VINS 기동 로그에 'publish_camera_pose: 1' 이 없음 — 새로 빌드한 VINS 인지·설정을 확인($ELOG)"
    kill -INT $EST 2>/dev/null; sleep 2; pkill -9 -P $EST 2>/dev/null; kill -9 $EST 2>/dev/null
    exit 1
  fi
  sleep 2
  python3 "$SRC/scripts/vins_tum_recorder.py" --topic /vins_estimator/camera_pose --msg-type pose \
    --output "$OUT" --ros-args -p use_sim_time:=true > /dev/null 2>&1 &
  local REC=$!
  sleep 3
  ros2 bag play "$BAG" --clock 400 > /dev/null 2>&1
  sleep 3
  kill -INT $REC 2>/dev/null; sleep 3
  kill -INT $EST 2>/dev/null; sleep 2
  kill -9 $REC $EST 2>/dev/null
  for P in $(pgrep -f "vins_estimator_nod[e]"); do kill -9 "$P" 2>/dev/null; done
  sleep 4
  # 외부값 출처(첫 판에서 한 번, 로그가 다 써진 뒤에): 로봇 설정 폴더 vins/extrinsic.yaml 을 썼으면 그 파일,
  #   로봇 외부값이 없거나 무효라는 줄이 있을 때만 config_file — 둘 다 아니면 조용히 틀린 값을 쓰지 않게 멈춘다(critic 2차).
  if [ ! -f "$EXTR" ]; then
    local used
    used=$(sed -n 's/.*robot extrinsic applied <- \(.*\) (robot_id=.*/\1/p' "$ELOG" | head -1)
    if [ -n "$used" ] && [ -f "$used" ]; then
      cp "$used" "$EXTR"; echo "외부값 출처: $used"
    elif grep -q "VINS extrinsic using image default\|robot extrinsic invalid" "$ELOG"; then
      cp "$CFG" "$EXTR"; echo "외부값 출처: config_file($CFG_SRC) — 로봇 외부값 없음·무효"
    else
      echo "[$1] 외부값 출처를 기동 로그에서 정하지 못함 — 멈춤($ELOG)"; exit 1
    fi
    # 궤적(TUM) 옆에도 남긴다 — /tmp 는 재부팅 때 지워진다
    cp "$EXTR" ~/ros2_ws/bag/${NAME}_extrinsic_used.yaml
  fi
  local n
  n=$(wc -l < "$OUT" 2>/dev/null || echo 0)
  echo "[$1] $n poses"
  [ "$n" -gt 0 ] || { echo "[$1] 궤적 0줄 — camera_pose 가 안 나왔다($ELOG)"; exit 1; }
}
for R in r1 r2 r3; do echo "===== $NAME $R ====="; run_one $R; done

echo ""
python3 "$SRC/scripts/eval/dynobs_stationary_eval.py" --extrinsic "$EXTR" \
  ~/ros2_ws/bag/${NAME}_r1.tum ~/ros2_ws/bag/${NAME}_r2.tum ~/ros2_ws/bag/${NAME}_r3.tum
echo "(자세 분리 평가는 bias_separation.py ... --extrinsic ~/ros2_ws/bag/${NAME}_extrinsic_used.yaml — estimate_extrinsic 1 이면 VINS 가 온라인으로 조금씩 고친다)"
echo "DYNOBS_DONE"
