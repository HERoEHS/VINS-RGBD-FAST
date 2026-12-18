#!/bin/bash
# VINS 쉬기 멈춤 재생 시험 1런: 노드 + TUM 기록기 + rest 주입기 + /proc 표본기 + bag 재생 → 3번 분석기 보고서
# 사용: TASK_WS=<작업공간> VINS_ROOT=<VINS-RGBD-FAST/> [REPLAY_DOMAIN=<id>] [STATIONARY=1] [SCENARIO=random|lift] \
#       rest_toggle_replay.sh <label> <config_yaml> <bag_dir> <out_dir> <seed> [toggles]
#   replay_one.sh 와 같은 규약(env -i, 전용 도메인, 잔존 노드 중단, md5 기록, PID kill 만, python SIGINT 래퍼).
#   종료 코드: 0 = 검사 FAIL 없음, 1 = FAIL 있음 또는 분석기 예외, 2 = 분석기 인자 오류, 3 = 잔존 노드, 4 = 입력 토픽 없음.
#   입력 토픽은 bag metadata.yaml 에 있는 것만 고르고, 녹화된 /vins_estimator/odometry 는 절대 틀지 않는다.
#   주입기는 bag 재생 시작과 동시에 띄운다. bag 이 끝나면 주입기→표본기→기록기→노드 순으로 정리한다.
set -u
LABEL=$1; CFG=$2; BAG=$3; OUT=$4; SEED=$5; TOGGLES=${6:-100}
TASK_WS=${TASK_WS:?task 작업공간 경로를 TASK_WS 로 지정}
VINS_ROOT=${VINS_ROOT:-$TASK_WS/src/edie_localization/VINS-RGBD-FAST/}
BIN=$TASK_WS/install/vins_estimator/lib/vins_estimator/vins_estimator_node
REC=$VINS_ROOT/scripts/vins_tum_recorder.py
INJ=$VINS_ROOT/scripts/eval/rest_toggle_injector.py
EVAL=$VINS_ROOT/scripts/eval/rest_toggle_eval.py
LEAD_S=${LEAD_S:-25}
SCENARIO=${SCENARIO:-random}
mkdir -p "$OUT"
LOG=$OUT/$LABEL.log; TUM=$OUT/$LABEL.tum; META=$OUT/$LABEL.meta
INJ_CSV=$OUT/$LABEL.inject.csv; PROC=$OUT/$LABEL.proc.csv; REPORT=$OUT/$LABEL.report.md

DOMAIN=${REPLAY_DOMAIN:-77}
ENVSETUP="source /opt/ros/humble/setup.bash; source /home/higony/ros2_ws/install/setup.bash; source $TASK_WS/install/setup.bash; export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=1"
CLEAN=(env -i HOME=$HOME PATH=/usr/bin:/bin USER=$USER bash -c)
PYWRAP="import signal,runpy,sys; signal.signal(signal.SIGINT, signal.default_int_handler); sys.argv=sys.argv[1:]; runpy.run_path(sys.argv[0], run_name='__main__')"

# 전용 도메인에 잔존 노드가 있으면 시작하지 않는다(replay_one.sh 와 동일)
LEFT=$("${CLEAN[@]}" "$ENVSETUP; timeout 10 ros2 node list --no-daemon 2>/dev/null")
if [ -n "$LEFT" ]; then
  echo "ABORT $LABEL: 도메인 $DOMAIN 에 잔존 노드: $LEFT" | tee "$META"; exit 3
fi

# bag 에 실제로 있는 입력 토픽만 고른다(녹화된 /vins_estimator/odometry 는 목록에 없다).
INPUT_TOPICS=(
  /edie/sensor/offset_imu
  /edie/sensors/camera/left/image_gray
  /edie/sensors/camera/left/depth
  /edie/diff_drive_controller/odom
  /joint_states
  /edie/l_leg_position_controller/command
  /edie/r_leg_position_controller/command
  /tf_static
)
# EXTRA_TOPICS: 실제 조건을 재현하려고 함께 틀 토픽(예: 녹화된 T3 들림 /edie/localization/lift — 들림 보류는 이 신호가 있어야 동작).
#   주입기가 같은 토픽을 내는 장면(SCENARIO=lift)에서는 쓰지 말 것.
for T in ${EXTRA_TOPICS:-}; do INPUT_TOPICS+=("$T"); done
SELECTED=()
if [ -f "$BAG/metadata.yaml" ]; then
  for T in "${INPUT_TOPICS[@]}"; do
    if grep -q "name: $T\$" "$BAG/metadata.yaml"; then
      SELECTED+=("$T")
    fi
  done
fi
if [ "${#SELECTED[@]}" -eq 0 ]; then
  echo "ABORT $LABEL: bag metadata.yaml 에서 입력 토픽을 찾지 못함: $BAG" | tee "$META"; exit 4
fi
TOPICS_ARG="--topics ${SELECTED[*]}"

BAG_DUR_S=$(awk '/^  duration:/{f=1;next} f && /nanoseconds:/{printf "%.3f", $2/1e9; exit}' "$BAG/metadata.yaml" 2>/dev/null)
BAG_START_NS=$(awk '/^  starting_time:/{f=1;next} f && /nanoseconds_since_epoch:/{print $2; exit}' "$BAG/metadata.yaml" 2>/dev/null)
BAG_END_S=""
[ -n "${BAG_START_NS:-}" ] && [ -n "${BAG_DUR_S:-}" ] && BAG_END_S=$(python3 -c "print('%.3f' % ($BAG_START_NS/1e9 + $BAG_DUR_S))")

{
  echo "label=$LABEL"; echo "domain=$DOMAIN"; echo "config=$CFG"; echo "config_md5=$(md5sum < "$CFG" | cut -d' ' -f1)"
  echo "binary=$BIN"; echo "binary_md5=$(md5sum < "$BIN" | cut -d' ' -f1)"
  echo "vins_head=$(git -C "$VINS_ROOT" rev-parse HEAD) dirty=$(git -C "$VINS_ROOT" status --porcelain | wc -l)"
  echo "bag=$BAG"; echo "topics=${SELECTED[*]}"; echo "start=$(date -Is)"
  echo "seed=$SEED"; echo "toggles=$TOGGLES"; echo "lead_s=$LEAD_S"; echo "extra_topics=${EXTRA_TOPICS:-}"; echo "scenario=$SCENARIO"
  echo "inject_csv=$INJ_CSV"; echo "proc_csv=$PROC"; echo "report=$REPORT"
  echo "bag_duration_s=${BAG_DUR_S:-unknown}"; echo "bag_end_s=${BAG_END_S:-unknown}"
} > "$META"

"${CLEAN[@]}" "$ENVSETUP; exec $BIN --ros-args -r __node:=vins_estimator -p config_file:=$CFG -p vins_folder:=$VINS_ROOT -p use_sim_time:=true" > "$LOG" 2>&1 &
EST=$!
sleep 6
"${CLEAN[@]}" "$ENVSETUP; exec python3 -c \"$PYWRAP\" $REC --topic /vins_estimator/odometry --msg-type odom --output $TUM --ros-args -p use_sim_time:=true" > "$OUT/$LABEL.rec.log" 2>&1 &
RECP=$!

# ③ /proc 표본기 — 노드 PID 하나만 본다. 1 s 마다 대략(수면 시간은 다음 표본 간격에 반영).
sampler() {
  trap 'exit 0' TERM INT
  echo "wall_s,rss_kb,cpu_ticks" > "$PROC"
  while kill -0 "$EST" 2>/dev/null; do
    now=$(date +%s.%N)
    rss=$(awk '/^VmRSS:/ {print $2}' "/proc/$EST/status" 2>/dev/null)
    ticks=$(awk '{print $14+$15}' "/proc/$EST/stat" 2>/dev/null)
    if [ -n "$rss" ] && [ -n "$ticks" ]; then
      echo "$now,$rss,$ticks" >> "$PROC"
    fi
    sleep 1 &
    wait $! 2>/dev/null
  done
}
sampler &
SAMP=$!
sleep 3

# ② 주입기 — bag 재생과 같은 시각에 띄운다
"${CLEAN[@]}" "$ENVSETUP; exec python3 -c \"$PYWRAP\" $INJ --scenario $SCENARIO ${INJ_SCRIPT:+--script $INJ_SCRIPT} --seed $SEED --toggles $TOGGLES --lead-s $LEAD_S --out $INJ_CSV" > "$OUT/$LABEL.inject.log" 2>&1 &
INJP=$!

# ④ bag 재생(입력 토픽만)
"${CLEAN[@]}" "$ENVSETUP; ros2 bag play $BAG --clock 400 $TOPICS_ARG" > "$OUT/$LABEL.play.log" 2>&1
sleep 1

stop_pid() {  # $1=PID $2=이름
  [ -n "${1:-}" ] || return 0
  kill -INT "$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 "$1" 2>/dev/null || return 0; sleep 0.5; done
  echo "warn: $2 가 15초 안에 끝나지 않아 SIGKILL" >> "$META"; kill -9 "$1" 2>/dev/null
}
# 주입기 → 표본기 → 기록기 → 노드 순
stop_pid $INJP injector
stop_pid $SAMP sampler
stop_pid $RECP recorder
stop_pid $EST estimator
wait $EST 2>/dev/null; RC=$?
{
  echo "end=$(date -Is)"; echo "estimator_exit=$RC"
  echo "reboots=$(grep -c 'system reboot' "$LOG")"
  echo "crash_markers=$(grep -c -E 'Segmentation fault|SIGSEGV|Assertion|terminate called|core dumped' "$LOG")"
  echo "tum_lines=$(wc -l < "$TUM" 2>/dev/null || echo 0)"
  echo "inject_lines=$(wc -l < "$INJ_CSV" 2>/dev/null || echo 0)"
  echo "proc_lines=$(wc -l < "$PROC" 2>/dev/null || echo 0)"
  echo "recorder_final=$(tail -1 "$OUT/$LABEL.rec.log" 2>/dev/null | cut -c1-120)"
} >> "$META"

# 분석기(ROS 없음)
ARGS=(--log "$LOG" --inject "$INJ_CSV" --tum "$TUM" --proc "$PROC" --report "$REPORT")
[ -n "${BAG_DUR_S:-}" ] && ARGS+=(--bag-duration "$BAG_DUR_S")
[ -n "${BAG_END_S:-}" ] && ARGS+=(--bag-end "$BAG_END_S")
[ "${STATIONARY:-0}" = 1 ] && ARGS+=(--stationary)
python3 "$EVAL" "${ARGS[@]}" > "$OUT/$LABEL.report.stdout" 2>&1
REPORT_RC=$?
echo "analyzer_exit=$REPORT_RC" >> "$META"
cat "$META"
[ -f "$REPORT" ] && cat "$REPORT"
# 분석기 종료 코드를 그대로 넘긴다(0 = FAIL 없음, 1 = FAIL·주입 0·분석기 예외, 2 = 인자 오류) — PR #19 리뷰 P2
exit "$REPORT_RC"
