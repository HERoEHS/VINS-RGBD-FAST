#pragma once

#include "utility.h"
#include "pinhole_calib_override.h"
#include <eigen3/Eigen/Dense>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vector>

// [SW1-1837] VIO 수치 안정성 수정 토글(clean A/B). 정의 시: IMU sqrt_info 상대 클램프 +
// 장기 preintegration(재init 갭) IMU factor 가드. 주석 처리하면 원본 동작(no-fix).
// [SW1-1837] VIO 수치 안정성 수정 토글. 정의 시: IMU sqrt_info 상대 클램프(조건수 ~1e7 제한)로
// 장기-dt/PD-loss covariance에서 LLT(cov⁻¹)가 P/V 1e26으로 폭발하던 문제 해결. 주석 처리하면 원본 동작.
// (clean 2×2: 클램프 단독으로 198m→2.74m. 장기-dt 가드는 불필요·단독 유해로 판명되어 미채택.)
#define VIO_NUMERIC_FIX

const double FOCAL_LENGTH = 460.0;
const int    WINDOW_SIZE  = 10;
const int    NUM_OF_CAM   = 1;
const int    NUM_OF_F     = 1000;

extern double INIT_DEPTH;
extern double MIN_PARALLAX;
extern int    ESTIMATE_EXTRINSIC;

extern double ACC_N, ACC_W;
extern double GYR_N, GYR_W;
extern double VEL_N_wheel, GYR_N_wheel;   // 휠 preintegration 노이즈 (VIW-Fusion)

extern std::vector<Eigen::Matrix3d> RIC;
extern std::vector<Eigen::Vector3d> TIC;
extern Eigen::Vector3d              G;

extern double      BIAS_ACC_THRESHOLD;
extern double      BIAS_GYR_THRESHOLD;
extern double      SOLVER_TIME;
extern int         NUM_ITERATIONS;
extern std::string EX_CALIB_RESULT_PATH;
extern std::string VINS_RESULT_PATH;
extern std::string IMAGE_TOPIC;
extern std::string DEPTH_TOPIC;
extern std::string IMU_TOPIC;
extern double      TD;
extern double      TR;
extern int         ESTIMATE_TD;
extern int         ROLLING_SHUTTER;
extern double      ROW, COL;

extern int IMAGE_SIZE;

extern double          DEPTH_MIN_DIST;
extern double          DEPTH_MAX_DIST;
extern unsigned short  DEPTH_MIN_DIST_MM;
extern unsigned short  DEPTH_MAX_DIST_MM;
extern int             MAX_CNT;
extern int             MAX_CNT_SET;
extern int             MIN_DIST;
extern int             FREQ;
extern double          F_THRESHOLD;
extern int             SHOW_TRACK;
// [SW1-1837] 평가 기록용 — 1 이면 show_track 0 이어도 /vins_estimator/camera_pose 만 발행. 운영은 0.
extern int             PUBLISH_CAMERA_POSE;
extern int             EQUALIZE;
extern int             FISHEYE;
extern std::string     FISHEYE_MASK;
extern std::string     CAM_NAMES;
// [SW1-1962] edie_vision 캘리브(정류 P) 경로. 비어 있지 않으면 시작할 때 한 번 읽어 CAMERA_CALIB 에 둔다.
// 재초기화 때도 이 값을 다시 쓴다 — 세션 도중 파일이 바뀌거나 잠깐 못 읽어도 카메라 값이 흔들리지 않게.
extern std::string     CAMERA_CALIB_FILE;
extern bool            CAMERA_CALIB_OK;
// [SW1-1959] CAMERA_CALIB_FILE 이 로봇 설정 폴더(camera/)에서 왔는지 — launch 가 알려 준다. 로봇 파일이 틀렸으면
// "이 로봇 캘리브가 망가졌다"는 뜻이라 WARN 이 아니라 ERROR 로 남긴다(이미지 기본 파일이 틀린 것과 구분).
extern bool            CAMERA_CALIB_FROM_ROBOT;
// [SW1-1959] 로봇 파일을 골랐을 때 launch 가 함께 넘기는 이미지 기본 캘리브(camera_v4l2.yaml 옆 파일). 로봇 파일을
// 못 쓰면 vio_edie.yaml 로 바로 가지 않고 이것부터 쓴다 — vision·도킹·probe 가 물러서는 값과 같게(PR #9 리뷰).
extern std::string     CAMERA_CALIB_DEFAULT_FILE;
extern bool            CAMERA_CALIB_DEFAULT_OK;
extern vins_calib::RectPinhole CAMERA_CALIB_DEFAULT;
extern vins_calib::RectPinhole CAMERA_CALIB;
extern int             STEREO_TRACK;
extern bool            PUB_THIS_FRAME;
extern Eigen::Matrix3d Ric;

extern std::vector<std::string> SEMANTIC_LABEL;
extern std::vector<std::string> STATIC_LABEL;
extern std::vector<std::string> DYNAMIC_LABEL;

extern int NUM_GRID_ROWS;
extern int NUM_GRID_COLS;

extern int FRONTEND_FREQ;

extern int USE_IMU;
extern int NUM_THREADS;

extern int STATIC_INIT;

extern int FIX_DEPTH;

// ===== Wheel odometry tight-coupling (VIW-Fusion 휠 factor 이식, SW1-1829) =====
extern int             USE_WHEEL;                 // 휠 factor 사용 여부 (0=미사용 → 기존 VINS 동작 유지)
extern std::string     WHEEL_TOPIC;               // 휠 오도메트리 토픽 (nav_msgs/Odometry)
extern Eigen::Matrix3d RIO;                        // 휠(odom) → body extrinsic 회전 (T_io)
extern Eigen::Vector3d TIO;                        // 휠(odom) → body extrinsic 병진
extern double          SX, SY, SW;                 // 휠 intrinsic 스케일 (vel x/y, yaw)
extern double          TD_WHEEL;                   // 휠 시간오프셋 초기값
extern int             ESTIMATE_EXTRINSIC_WHEEL;   // Step2: 휠 extrinsic 온라인 추정 (0=고정)
extern int             ESTIMATE_INTRINSIC_WHEEL;   // Step2: 휠 intrinsic 온라인 추정 (0=고정)
extern int             ESTIMATE_TD_WHEEL;          // Step2: 휠 td 온라인 추정 (0=고정)

// ===== Zero-velocity Update (ZUPT, SW1-1837) =====
extern int    USE_ZUPT;          // 정지 시 속도 0 제약 사용 여부 (0=미사용)
extern double ZUPT_VEL_THRESH;   // 정지 판정: 평균 wheel 선속도 임계 [m/s]
extern double ZUPT_GYR_THRESH;   // 정지 판정: 평균 wheel 각속도 임계 [rad/s]
extern double ZUPT_WEIGHT;       // zero-velocity 잔차 가중치 (클수록 강하게 0)

// ===== 정지 시 중력 재정렬 (SW1-1837, gravity realignment at standstill) =====
extern int    USE_GRAVITY_ALIGN;          // 정지 프레임 acc 평균으로 잔여 roll/pitch 사후 교정 (0=미사용)
extern double GRAVITY_ALIGN_WEIGHT;       // 잔차 가중치 = 1/σ_angle [1/rad]
extern double GRAVITY_ALIGN_VEL_THRESH;   // 정지 판정: 평균 wheel 선속도 임계 [m/s] (ZUPT와 별도 — use_zupt:0이어도 동작)
extern double GRAVITY_ALIGN_GYR_THRESH;   // 정지 판정: 평균 wheel 각속도 임계 [rad/s]
extern double GRAVITY_ALIGN_MIN_ANGLE;    // [rad] 모드 2/3: 발동 임계 — 이 미만 오차는 보정 안함
extern double GRAVITY_ALIGN_MAX_ANGLE;    // [rad] 모드 2/3: 1회 보정 상한 — marg prior 소각 근사 유효 범위
extern double GRAVITY_ALIGN_COOLDOWN;     // [s]   모드 2/3: 발동 간 최소 간격 — 연쇄 발동 churn 방지

// ===== Accelerometer-bias prior (SW1-1836) =====
extern int    USE_ACC_BIAS_PRIOR;   // acc bias를 target(0)으로 당기는 prior 사용 여부 (0=미사용)
extern double ACC_BIAS_PRIOR_W_XY;  // 수평(ax,ay) prior 가중치 (클수록 강하게 0)
extern double ACC_BIAS_PRIOR_W_Z;   // 수직(az) prior 가중치 (이미 정확 → 보통 0)

// ===== Vertical-velocity soft constraint (SW1-1837, planar-motion Level1) =====
extern int    USE_VERTICAL_VEL;     // 월드 수직속도 Vz를 0으로 상시 당기는 제약 사용 여부 (0=미사용)
extern double VERTICAL_VEL_WEIGHT;  // 잔차 가중치 (클수록 강하게 0). σ≈1/w [m/s]

// ===== Ground-plane constraint (SW1-1837, VIW-Fusion plane_factor 이식) =====
extern int    USE_PLANE;                        // 지면평면 제약 사용 여부 (0=미사용)
extern double PITCH_N_INV, ROLL_N_INV, ZPW_N_INV;  // 평면 잔차 sqrt_info (pitch/roll 자세, z 높이)

// ===== Body-frame NHC (SW1-1837, planar-motion Level2) =====
extern int    USE_BODY_NHC;               // 바디(바퀴) 프레임 vy·vz≈0 제약 사용 여부 (0=미사용)
extern double NHC_Y_WEIGHT, NHC_Z_WEIGHT; // 잔차 가중치 (횡/수직). σ≈1/w [m/s]

// ===== Wheel velocity outlier 게이팅 (SW1-1837) =====
// 비물리적 속도 글리치(예: 타임스탬프 dt→0로 106 m/s)를 적분 전 하드 드롭해 발산 방어.
extern int    USE_WHEEL_VEL_GATE;  // wheel 속도 outlier 게이팅 사용 여부 (0=미사용)
extern double WHEEL_VEL_MAX;       // 선속도 |v| 상한 [m/s], 초과 샘플 드롭
extern double WHEEL_GYR_MAX;       // 각속도 |w| 상한 [rad/s], 초과 샘플 드롭

// ===== [SW1-1837] 이벤트 게이팅 (Phase 1: 다리각) =====
// 다리 인출입 중엔 휠(v=w=0 주장)·plane(수평 강제)·vert(vz=0 강제)가 전부 틀린 제약이 됨
// (07-13 실측: 다리 스윙 순간 자세 오차 1.6~3.4° 주입) → 이벤트 시각 구간의 factor를 skip.
extern int         USE_EVENT_GATING;   // 마스터 토글 (0=기존 동작 유지)
extern int         GATE_LEG;           // 다리각 이벤트 게이팅 사용 여부
extern double      LEG_POS_MIN;        // [rad] 정착 기준점 대비 변위 시작 임계(엔코더 LSB 플리커 면역)
extern double      LEG_RATE_MIN;       // [rad/s] 진행 중 '아직 움직임' 판정 임계(종료·정착용)
extern double      LEG_CMD_POS_MIN;    // [rad] 명령-실측 차 시작 임계(선행 트리거)
extern double      LEG_PRE_MARGIN;     // [s] 시작 소급 마진
extern double      LEG_POST_MARGIN;    // [s] 종료 후 유지 마진
extern double      GATE_MAX_DURATION;  // [s] 연속 게이팅 상한(휠 앵커 상실 발산 방지)
extern std::string LEG_STATE_TOPIC;    // 다리 실측 각도 토픽 (joint_states)
extern std::string LEG_CMD_TOPIC_L;    // 왼다리 위치 명령 토픽
extern std::string LEG_CMD_TOPIC_R;    // 오른다리 위치 명령 토픽

// ===== 고속 회전 비전 게이팅 (SW1-1837, yaw 드리프트 처방) =====
//   GT 확정: gyro yaw −0.11%로 거의 완벽, VINS 융합 −2%(비전이 고속 스핀서 오염).
//   고속 회전 프레임의 재투영 factor를 skip → 그 구간 gyro(IMU preint)에 위임.
extern int    USE_YAW_GATING;        // 마스터 토글 (0=기존 동작 유지)
extern double YAW_GATE_GYR_THRESH;   // [rad/s] 프레임 평균 |ω−Bg| 이 값 초과 시 비전 관측 skip

// ===== 스핀 중 accel 신뢰 강등 (SW1-1837, 전방 활주 처방) =====
//   스핀 중 원심가속 ω²r(레버 0.1056m)이 중력 기울기 1~2°로 오해돼 회전 비례 전방
//   활주(닫힌루프 잔여 오차 지배)를 만든다(v10 포렌식 07-26). 고속 회전 샘플의 acc
//   노이즈만 인플레 → 자세는 gyro, 위치는 휠에 위임. 근거·수치는 spin_acc_deweight.h.
extern int    USE_SPIN_ACC_DEWEIGHT;         // 마스터 토글 (0=기존 동작 유지)
extern double SPIN_ACC_DEWEIGHT_GYR_THRESH;  // [rad/s] 샘플 |ω−Bg| 초과 시 발동
extern double SPIN_ACC_DEWEIGHT_FACTOR;      // acc 노이즈 σ 배율 (>1)

// ===== Bg_z 잠금 (SW1-1837, yaw 드리프트 최종 처방) =====
//   최적화기가 yaw 불일치를 Bg_z(gyro z-bias)로 도피시켜 참값의 15~40배로 과대추정하는
//   것이 yaw 드리프트의 단일 지배 원인(인과 봉인 probe: 고정 시 v7 −24°→−2.7°).
//   발동은 상태 기반(정지 지속 + 추정 안정 + 크기 가드) — 시간 고정 delay는 검증 bag
//   안무 의존이라 B2C(시동 직후 조작)에 부적합했음. 조건별 근거는 bgz_lock.h 참조.
extern int    USE_BGZ_LOCK;       // 0=기존 동작 유지, 1=상태 조건 성립 시 Bg_z 고정
extern double BGZ_LOCK_DELAY;     // [s] 첫 최적화 후 최소 대기(1s 과도 스파이크 회피 벨트)
extern double BGZ_LOCK_STILL_SEC; // [s] 정지 지속 요구 시간(= 안정성 판정 창 길이)
extern double BGZ_LOCK_STAB_MAX;  // [rad/s] 창 내 Bg_z 변동폭(max-min) 허용 상한
extern double BGZ_LOCK_FALLBACK_SEC; // [s] 정지 누적 시 중앙값 폴백 발동(요동 세션 대응, <=0=off)
extern double BGZ_LOCK_MAX;       // [rad/s] |추정 − 정지 실측| 허용 상한(괴리 시 잠금 보류)
                                  //   구 절대 크기 가드에서 변경 — warm 참 bias(온도 표류)와
                                  //   인플레는 크기로 구분 불가, 정지 실측과의 거리로만 구분됨
extern double BGZ_RELOCK_DELTA;   // [rad/s] 재잠금 문턱: |정지 실측 − 잠금값| 초과 시
                                  //   온도 표류 추종 갱신 (<=0=재잠금 off)
extern double BGZ_RELOCK_WIN_SEC; // [s] 재잠금 판정용 연속 정지 창(=중앙값 창). 실기
                                  //   온도 표류 관찰로 튜닝 대상(cold bag 미검증)
extern double BGZ_RELOCK_COOLDOWN;// [s] 재잠금 최소 간격 — 잦은 갱신 방지

// ===== 고주기 body TF (SW1-1837) =====
//   기본 body TF는 윈도 최적화 후 발행이라 실기 100~500ms 지연 — rviz TF 비교·실시간
//   소비(nav/도킹)에 부적합. 1이면 IMU 전파 자세(imu_propagate와 동일)를 100Hz 스로틀로
//   map→body TF 송출하고 저주기 송출은 중단(이중 소스 널뛰기 방지).
extern int PUB_HF_BODY_TF;        // 0=기존(최적화 후 저주기), 1=IMU 전파 고주기 TF
extern double HF_BODY_TF_RATE_HZ; // [Hz] 고주기 TF 발행률 상한(스로틀). 무선 원격 구독 시
                                  //   pps가 링크를 좌우 — 상세는 yaml 주석(운용 규약)
extern double HF_BODY_TF_TAU;     // [s] 고주기 TF 발행단 스무딩 시정수(예측-보정 스냅 떨림
                                  //   감쇠). 클수록 부드럽지만 반응 지연 증가. <=0=스무딩 끔

// ===== rviz 비교용 VINS footprint TF (SW1-1837) =====
//   body(IMU)는 축중심에서 TIO(0.1056,0,-0.0941)m 떨어져 있어 실 로봇 base_link와
//   그냥 겹치면 항상 ~14cm 어긋나 보임(회전 시 레버암 원). 1이면 body에 정적 자식
//   vins/base_link(=RIO/TIO)·vins/base_footprint를 붙여 bringup TF와 같은 의미의
//   점끼리 비교 가능. base_footprint는 diff_drive가 부모(odom→)를 이미 갖고 있어
//   이름 충돌 금지 → vins/ 네임스페이스 필수.
extern int PUB_VINS_FOOTPRINT_TF; // 0=끔(기본), 1=vins/base_link·vins/base_footprint 정적 TF

// ===== 도킹 소비용 odom→base_vins TF =====
//   도킹 앵커(odom 트리)와 전파 오도메트리가 같은 추정기를 써야 드리프트가 상쇄된다.
//   1이면 VINS body pose에 body→base_footprint 환산(RIO/TIO + 바퀴반지름)을 합성해
//   odom→base_vins 간선을 발행 — EKF 시절 odom→base_ekf 병행 발행과 같은 패턴.
//   발행 경로는 map→body와 대칭: HF 켜짐=HF 블록(스무딩 적용), 꺼짐=pubTF 저주기.
//   같은 sendTransform(vector)로 묶어 패킷 수 불변(08-05 ESP32 무선 이력 참조).
//   ⚠️ child를 body로 바꾸지 말 것 — map→body와 이중부모가 되어 트리 플리핑.
extern int PUB_ODOM_BASE_VINS_TF; // 0=끔(기본), 1=odom→base_vins 발행

// ===== 게이지 슬라이드 가드 (SW1-1866) =====
//   동적 장애물(초근접+화면 점령)이 marg prior를 오염시키면 매 solve 창 전체가 게이지
//   (불관측) 방향으로 일정량 이동하는 폭주가 발생: yaw 13~16°/solve(-90~-160°/s 연속
//   회전) — yaw만 막으면 병진 게이지로 압력이 전이(0.26~1.5m/s 활주, A/B 실증) →
//   yaw+병진 동시 봉쇄로 게이지 자유 방향 밀폐. 검출='같은 물리 프레임의 solve 간
//   재추정 이동'(정상: yaw 0.0x°·위치 mm), 처치=창+marg prior 선형화점 역변환.
//   원리 상세: yaw_slide_guard.h
// ===== 정지 상대운동 잠금 (SW1-1866) =====
//   정지 확정(휠+gyro 합의) 구간의 인접 프레임에 '상대 위치·yaw=0' 관측을 주입 —
//   오염 비전이 새 프레임을 돌려 놓는 '배치 오차'(사후 가드의 사각)를 태어날 때 차단.
extern int    USE_STILL_MOTION_LOCK;    // 0=끔, 1=정지 구간 상대운동 잠금
extern double STILL_LOCK_POS_W;         // 위치 가중치 = 1/σ_p [1/m]
extern double STILL_LOCK_YAW_W;         // yaw 가중치 = 1/σ_yaw [1/rad]

extern int    USE_GAUGE_SLIDE_GUARD;    // 0=끔, 1=검출+역변환(yaw·병진)
extern int    USE_STILL_CUM_GUARD;      // 0=끔, 1=정지 창 누적 xy 변위 상한(총량 유계)
extern double STILL_CUM_XY_MAX;         // [m] 정지 창 앵커 대비 누적 xy 상한
extern double STILL_CUM_Z_MAX;          // [m] 정지 창 z 래칫 상한(0=끔) — 앵커는 창 간 계승
extern int    KEEP_WHEEL_IN_LEG_EVENT;  // 1=다리 이벤트 중 휠 factor 유지(기본) 0=하드 skip 롤백
extern double YAW_SLIDE_GUARD_THRESH;   // [rad] 주행 중 solve당 yaw 이동 문턱(기본 3°)
extern double POS_SLIDE_GUARD_THRESH;   // [m]   주행 중 solve당 위치 이동 문턱(기본 0.05)
extern double YAW_SLIDE_GUARD_STILL_THRESH;  // [rad] 정지 확정 시 문턱(기본 0.1° — pose 고정)
extern double POS_SLIDE_GUARD_STILL_THRESH;  // [m]   정지 확정 시 문턱(기본 0.005)
extern int    GUARD_ESCALATION_MAX;     // 정화 없는 연속 prior 절제 상한(0=비활성) — 도달 시 조기 재초기화
// [SW1-1883] IMU·휠 사전적분 구간 최대 길이[s] — 이보다 긴 구간의 factor는 최적화·marg에서 제외(업스트림
//   하드코딩 10.0의 YAML 노출). 게이트 탈락 = 창 분단이므로 gaugeSlideGuard의 절제 보류 판정도 이 값을 쓴다.
extern double PREINT_MAX_DT_S;
// [SW1-1883 후속] 슬롯 적분 상한[s] — 다음 SECOND_NEW로 슬롯 WINDOW_SIZE-1 누적이 이 값을 넘으면 키프레임 강제.
//   0=끔(업스트림 동작). 게이트(PREINT_MAX_DT_S)보다 충분히 작게 두어 창 분단을 원천 차단하는 용도.
extern double KEYFRAME_FORCE_PREINT_DT_S;
// [SW1-1883 후속] IMU/휠 스탬프 간극 상한[s] — 직전 샘플 대비 Δt가 이 값을 넘거나(전방 점프) −이 값 미만이면(후방 점프)
//   이미지 불연속과 같은 경로로 추정기 재시작. 0=끔(기존: 역행 샘플만 폐기). 휠은 녹화 중 CM 정지(0.8~1.5 s)가 있어 기본 끔.
extern double IMU_GAP_MAX_S;
extern double WHEEL_GAP_MAX_S;
// [SW1-1959 도킹 위치 나이] 영상 수신 공백이 이 값[s]을 넘으면 HF 위치(imu_propagate·HF TF) 발행 중단. 0=끔.
extern double HF_IMAGE_TIMEOUT_S;
// [SW1-2155 E-2] 밀림 문 [s] — VINS 밀림 L(IMU 시각 − 마지막 해의 프레임 시각)이 이 값을 넘는 동안 HF 위치 발행 중단,
//   L ≤ 값 − 0.5 s 면 재개. 0 = 끔(키가 없으면 0), 1.0 미만은 끔으로 고침. 그림자 문·[HF-LAG] 60 s 줄은 이 값과 무관하게 늘 남는다.
extern double HF_LAG_MAX_S;
// [SW1-2155 E-4] 밀림 상한 [s] — 뒷단이 꺼낸 프레임의 밀림(최신 IMU 시각 − (헤더 + td))이 이 값을 넘으면 그 프레임을 건너뛰고
//   줄의 더 새 프레임으로 넘어간다(가장 새 프레임·초기화 중·간격 1.0 s 넘김이면 처리). 0 = 끔(키가 없으면 0), 0.3 미만은 끔으로 고침.
//   [LAG-CAP] 60 s 줄은 이 값과 무관하게 늘 남는다(끄면 그림자 상한 1.0 s 로 셈만). 문서 doc/LAG_CAP.md
extern double LAG_CAP_S;

// ===== failureDetection 문턱 (SW1-1866 08-10, R1) =====
//   원래 estimator.cpp::failureDetection()에 매직넘버로 박혀 있던 값들(Day-1 규칙 6 위반).
//   키가 없으면 종전 하드코딩 값이 그대로 들어가므로 **기본 동작 무변경**이고, 실기에서
//   문턱만 바꿔 재현·롤백할 경로가 생긴다. 값 자체의 타당성은 R2에서 별도로 다룬다.
extern double FAILURE_BA_MAX;   // [m/s²]  가속도 bias 노름 상한 (종전 2.5)
extern double FAILURE_BG_MAX;   // [rad/s] 자이로 bias 노름 상한 (종전 1.0)
extern double FAILURE_DP_MAX;   // [m] solve 간 위치 점프 상한 (종전 5.0) — **프레임 간 델타**라
                                //     누적 드리프트는 원리적으로 못 본다(R2가 보강)
extern double FAILURE_DZ_MAX;   // [m] solve 간 z 점프 상한 (종전 1.0)

// ===== 휠 회전 잔차 주변화 (SW1-1837, yaw 드리프트 처방) =====
//   휠 twist는 +65ms 지연(diff_drive_controller rolling mean)으로 회전 전이 구간서
//   틀린 delta_q를 만들어 몸체 yaw를 오염(v7 A/B: 잔차 제거 시 드리프트 −45%·결정론 회복).
//   1이면 휠 factor를 위치 3x3 제약만으로 재구성(회전은 gyro가 우월: GT −0.11% vs 휠 +2.7%).
extern int    WHEEL_ROT_MARGINALIZE; // 0=기존 6자유도 유지, 1=회전 잔차 주변화

// ===== 정지 yaw 래칫 가드 (SW1-1866 08-04, v14 굽힘 타임라인 실증) =====
//   정지 창에서 창 전체 yaw의 문턱 이하 미세 게이지 슬라이드 총량 유계.
extern double STILL_CUM_YAW_MAX_DEG;  // [deg] 정지 창 누적 yaw 상한 (<=0 비활성)

// ===== 재초기화 pose 시드 계승 (SW1-1866 reboot-pose-seed) =====
//   조기 재초기화(4선) 시 마지막 건전 pose를 시드로 발행단 합성 — 원점 점프 제거.
extern int    USE_REBOOT_POSE_SEED;   // 0=기존(원점 복귀), 1=시드 계승
//   [SW1-1936] 다리를 '시드 자세 시각 → 확정'으로 얹는다(1, 키 없으면 1). 0=옛 동작(캡처 시각부터·원시 적분).
extern int    REBOOT_SEED_BRIDGE_ALIGN;
//   [SW1-1938] 다리 끝을 '새 세션 원점 시각'에 맞춘다(1, 키 없으면 1; ALIGN 1 일 때만 의미).
//   0=옛 동작(확정 시각까지 — 회전 중 재초기화 때 [원점, 확정] 이중 계산·비운 IMU 미계산).
extern int    REBOOT_SEED_BRIDGE_ORIGIN;
//   [SW1-2155 E-1] 재시작 뒤 첫 처리 전, IMU 첫 표본보다 오래된 프레임을 버린다(1, 키 없으면 1).
//   0=옛 동작(묵은 프레임마다 다음 IMU 표본 하나를 거짓 dt 로 되풀이 적분).
extern int    STALE_FRAME_DROP;
//   [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 값 쓰기 — 비트 스위치(키가 없으면 0 = 옛 동작).
//   1 정지 경보 · 2 워밍업 게이트·Bg_z 잠금·[INIT-DIAG] 바퀴 칸 · 4 시드 누적기 깃발 · 8 z 앵커 계승.
//   비트 이름은 frame_time_wheel.h kBit*.
extern int    WHEEL_FRAME_TIME;

// ===== 정지 중 발산 가드 (SW1-1866 08-11) =====
//   failureDetection의 Δp/Δz는 solve 간 델타라 누적 이탈을 원리적으로 못 본다(40m 이탈
//   중 미발동 실측). 그 결과 '재부팅 전 폭주'가 정지창 오차의 최대 성분이 된다
//   (런별 441mm~37,660mm). 휠이 확정 정지인 동안의 VINS 창 변위로 그걸 직접 잡는다.
//   값은 전부 yaml 노출 — 확실한 값이라도 cpp에 박으면 나중에 추적이 안 된다(08-11 지시).
extern int    USE_STILL_DRIFT_GUARD;    // 0=기존 동작 유지, 1=가드 활성
extern double STILL_DRIFT_MAX;          // [m]  창 변위 상한 (설계상 STILL_CUM_XY_MAX와 동일값)
extern double STILL_DRIFT_WINDOW_SEC;      // [s]  변위 측정 창 — 지속 정지 창보다 짧아야 함
extern double STILL_CHECK_DURATION_SEC;    // [s]  지속 정지 요구 (주행 중 '일시정지' 배제용)
extern double STILL_CHECK_XY_TOL;    // [m]  그 구간 휠 병진 허용치
extern double STILL_CHECK_YAW_TOL_DEG;// [deg] 그 구간 휠 회전 허용치 — 제자리 회전 배제
extern int    STILL_DRIFT_CONSEC;       //      연속 초과 solve 수 (단발 노이즈 배제)
// [SW1-1922 09-25] '지속 정지'에 몸체 운동 검사 추가 — 휠은 조용해도 다리 동작·외란으로 몸체가
//   움직이면(v15 217 s 기울었다 복귀, IMU 2~3 cm 실이동) 판정을 건너뛰고 연속 카운터를 되돌린다.
extern double STILL_DRIFT_GYRO_BUSY;          // [rad/s] 창 안 자이로 노름 평균 상한. ≤0 = 검사 안 함
extern double STILL_DRIFT_LEG_GATE_EXTEND_SEC; // [s] 다리 게이트 '구간' 겹침 검사 + 강제 종료 구간 끝 연장. <0 = 검사 안 함

// ===== 출력 map 핀 (SW1-1866 vins-output-map-anchor) — 표시 전용, 추정기 무접촉 =====
extern int    USE_OUTPUT_MAP_ANCHOR;  // 0=세션 프레임 발행(현행), 1=map 핀 합성

// ===== init/출발 워밍업 게이트 (SW1-1866) — 전부 표본 수 조건(시간 상수 금지) =====
extern int    WARMUP_GATE_STILL_SAMPLES;   // 1단 정지 실증 연속 표본 수 (<=0 게이트 비활성)
extern int    WARMUP_GATE_IMU_SAMPLES;     // 2단 IMU 표본 축적 수 (ALICE 100 선례)
extern int    WARMUP_GATE_MOVING_SAMPLES;  // 조기 폴백: 주행 연속 실증 표본 수 (<=0 없음)
extern int    WARMUP_GATE_BUDGET_SAMPLES;  // 예산 폴백: 총 관측 상한 (무한 대기 금지)

// ===== [SW1-2304] 충전 중 쉬기(rest pause) — 기본 꺼짐(0)이면 지금 동작 그대로 =====
//   설계: bag/analysis/vins_rest_pause_20261217/DESIGN_v0.4.md §2·§6
extern int         REST_PAUSE_ENABLE;            // 0=끔(기본), 1=rest 신호로 계산 멈춤
extern std::string REST_PAUSE_TOPIC;             // std_msgs/String "rest"/"awake" 토픽
extern double      REST_PAUSE_STALE_S;           // 신호 나이가 이보다 크면 끊김
extern double      REST_PAUSE_ENTER_HOLD_S;      // rest 연속 유지 시간
extern double      REST_PAUSE_SEED_MAX_AGE_S;    // 정화 pose 시드 나이 상한
extern double      REST_PAUSE_BUFFER_KEEP_S;     // 쉬는 동안 버퍼에 남길 최근 시간
extern std::string REST_PAUSE_LIFT_TOPIC;        // 들림 상태 토픽(std_msgs/String JSON 1 Hz)
extern double      REST_PAUSE_LIFT_STALE_S;      // 들림 신호 나이 상한 [s]
extern double      REST_PAUSE_LIFT_HOLD_MAX_S;   // 신선한 들림 보류 상한(깬 뒤 경과) [s]
extern int         REST_PAUSE_INIT_IMU_STILL;    // 쉬기 깸 세션 문지기에 IMU 정지 조건 추가
extern double      REST_PAUSE_INIT_WAIT_MAX_S;   // 엄격 모드 최대 유지 시간
extern double      REST_PAUSE_IMU_STILL_WINDOW_S;
extern double      REST_PAUSE_IMU_STILL_ACC_STD_MAX;
extern double      REST_PAUSE_IMU_STILL_GYR_MAX;

void readParameters(rclcpp::Node* node);

enum SIZE_PARAMETERIZATION
{
    SIZE_POSE      = 7,
    SIZE_SPEEDBIAS = 9,
    SIZE_FEATURE = 1
};

enum StateOrder
{
    O_P  = 0,
    O_R  = 3,
    O_V  = 6,
    O_BA = 9,
    O_BG = 12
};

enum NoiseOrder
{
    O_AN = 0,
    O_GN = 3,
    O_AW = 6,
    O_GW = 9
};
