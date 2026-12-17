#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <thread>
#include <tuple>

#include "../feature_manager/feature_manager.h"
#include "../initial/initial_alignment.h"
#include "../initial/initial_ex_rotation.h"
#include "../initial/initial_sfm.h"
#include "../initial/solve_5pts.h"
#include "../utility/parameters.h"
#include "../utility/tic_toc.h"
#include "../utility/utility.h"

#include "../feature_tracker/feature_tracker.h"

#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/header.hpp>

#include "../factor/imu_factor.h"
#include "../factor/wheel_factor.h"
#include "../utility/leg_event_detector.h"
#include "../utility/bgz_lock.h"
#include "../utility/warmup_init_gate.h"
#include "../utility/rest_pause.h"  // [SW1-2304] 충전 중 쉬기(rest pause) — ImuStillWindow
#include "../utility/init_motion_diag.h"  // [SW1-2155 후속] [INIT-DIAG] 진단 줄
#include "../utility/frame_time_wheel.h"  // [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 값
#include "../utility/depth_adopt_probe.h"
#include "../utility/reboot_seed.h"   // [SW1-1936] BridgeSnap·MotionGatedYaw 멤버
#include "../utility/hf_image_gate.h"
#include "../utility/hf_lag_gate.h"  // [SW1-2155 E-2] 밀림 문·[HF-LAG] 기록
#include "../utility/lag_cap.h"      // [SW1-2155 E-4] 밀림 상한 — L_pop 계산
#include "../utility/fail_cause.h"
#include "stale_frame_gate.h"
#include <cstdlib>
#include "../factor/marginalization_factor.h"
#include "../factor/pose_local_parameterization.h"
#include "../factor/projection_factor.h"
#include "../factor/projection_td_factor.h"
#include <ceres/ceres.h>

#include <opencv2/core/eigen.hpp>
#include <queue>
#include <unordered_map>

#include <sophus/se3.h>
#include <sophus/so3.h>

class Estimator
{
public:
    Estimator();

    void setParameter();

    // interface
    void processIMU(double t, const Vector3d &linear_acceleration,
                    const Vector3d &angular_velocity);

    void processImage(map<int, Eigen::Matrix<double, 7, 1>> &image, const std_msgs::msg::Header &header);

    void setReloFrame(double _frame_stamp, int _frame_index, vector<Vector3d> &_match_points,
                      Vector3d _relo_t, Matrix3d _relo_r);

    // internal
    void clearState();

    bool initialStructure();

    bool visualInitialAlign();

    bool visualInitialAlignWithDepth();

    bool relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l);

    void slideWindow();
    // [SW1-1883 후속] 스탬프 간극 재시작 요청 — 콜백 스레드가 세우고(잠금 없음), processImage의 IMU 대기 루프가
    //   보면 즉시 반환, 백엔드 스레드가 다음 프레임 전에 자기 잠금 아래에서 clearState. 콜백에서 m_backend를 잡으면
    //   백엔드가 IMU를 기다리며 잠금을 쥔 상태라 교착(09-04 GON 1차 실증).
    std::atomic<bool> reset_request_{false};
    // [SW1-1959 도킹 위치 나이] 마지막 영상 수신 시각 — 트래커 스레드가 쓰고 inputIMU(콜백 스레드)가 읽는다.
    //   clearState 에서 지우지 않는다: 재시작 직후 "아직 못 받음"으로 돌아가면 차단이 풀려 버린다.
    std::atomic<hf_image_gate::TimePoint> last_image_arrival_{hf_image_gate::kNoImageYet};
    hf_image_gate::CutTracker             hf_cut_;  // 콜백 스레드 전용(rclcpp::spin 단일 스레드)
    // [SW1-2155 E-2] 마지막 해의 프레임 시각(Headers[frame_count] + td) — 밀림 L = IMU 시각 − 이 값. 처음·clearState 뒤 NaN(해 없음).
    //   m_propagate 로 지킨다: updateLatestStates(백엔드)가 쓰고, clearState(백엔드·트래커)가 NaN 을 넣고, inputIMU 가 읽는다.
    //   latest_time 은 predict 가 IMU 마다 앞당기므로 따로 둔다.
    double latest_solve_time_{std::numeric_limits<double>::quiet_NaN()};
    // 밀림 문·그림자 문·60 s 창 — IMU 콜백 스레드 전용. clearState 가 직접 지우지 않는다(다른 스레드라 경합) —
    //   IMU 스레드가 latest_solve_time_ 의 NaN 을 보고 스스로 처음으로 돌린다.
    hf_lag_gate::PublishGate hf_lag_;
    hf_lag_gate::Monitor     hf_lag_mon_;
    // [SW1-2155 E-4] 최신 IMU 시각 — inputIMU(IMU 콜백 스레드)가 쓰고 뒷단 스레드의 밀림 상한 판단이 읽는다. 처음 NaN(IMU 없음).
    //   nodelet 의 옛 last_imu_t 는 IMU 콜백과 트래커(영상 불연속 때 0 으로)가 둘 다 쓰므로 따로 둔다. clearState 는 건드리지 않는다.
    std::atomic<double> latest_imu_t_{std::numeric_limits<double>::quiet_NaN()};
    double              latestImuT() const { return latest_imu_t_.load(); }
    // 꺼낼 때 밀림 L_pop = 최신 IMU 시각 − (헤더 + td). td 를 읽으므로 m_backend 를 쥔 뒷단 스레드에서만 부른다.
    double lagPop(double header_t) const { return lag_cap::lagPop(latestImuT(), header_t, td); }
    // [SW1-1883] 창 분단 판정(진단) — 슬롯 1..frame_count 중 IMU 사전적분 sum_dt가 max_dt_s를 넘는 첫 슬롯(없으면 -1).
    //   양수면 최적화·marg가 그 구간 factor를 빼서 창이 끊긴 상태. MARG-GUARD 로그 정보용.
    int  preintGapSlot(double max_dt_s) const;
    // [SW1-1883 후속] 슬롯 적분 상한 강제 키프레임 — SECOND_NEW로 판정된 프레임이 슬롯 WINDOW_SIZE-1 누적을
    //   KEYFRAME_FORCE_PREINT_DT_S를 이미 넘었으면 true(호출부가 MARGIN_OLD로 전환). NON_LINEAR·창 충만 시만.
    bool applyPreintSlotCap();
    // [SW1-1883] marginalize()가 prior를 못 만든(n==0) 경우의 공통 정리 — 새 info와 옛 prior를 모두 버린다.
    void discardMarginalizationPrior(MarginalizationInfo *info, const char *where);

    // [SW1-1880] static init 발동 시 all_image_frame 전 항목에 창 자세 부여
    // (processImage에서 분리 — 장부>창 결함의 단위 검증을 위해 메서드화)
    void assignStaticInitPoses();

    void slideWindowNew();

    void slideWindowOld();

    void solveOdometry();

    void optimization();

    void vector2double();

    void double2vector();

    bool failureDetection();
    // [SW1-1866 reboot-pose-seed] failure 확정 후·clearState 전에 호출 — 시드 캡처
    void captureRebootSeed(double stamp);
    // 재init 완료 시 다리(휠/gyro 델타)를 얹어 T_seed 확정
    void finalizeRebootSeed();
    // [SW1-2304] 충전 중 쉬기 — 최소 접근자·버퍼 자르기·문지기 엄격 모드
    bool   seedPending() const { return seed_pending_; }
    double cleanPoseT() const { return clean_pose_t_; }
    // captureRebootSeed 의 앵커 분기 조건과 같은 조건(오염 실증 + 앵커 이력 + 오염 시작 전 래치)
    bool   anchorSeedValid() const;
    void   trimInputBuffersBefore(double cutoff_t);
    std::size_t imuBufferSize();
    // 트래커 스레드가 원자 깃발로 요청만 세운다 — 실제 warmup_gate_.setStrict() 는 processIMU 가 소비
    void   armRestWake(double t_data, bool strict);
    // 들림 토픽 콜백(노드 실행기 스레드)이 잠금 없이 저장 — processIMU(백엔드)가 읽는다
    void   noteLiftInfo(int info, int64_t steady_ns)
    {
        lift_info_.store(info);
        lift_recv_ns_.store(steady_ns);
    }
    // [REBOOT-SEED] 로그 줄 끝에 " 까닭=<tag>" 를 붙인다. nullptr/"" 이면 붙이지 않는다.
    void   setSeedReasonTag(const char* tag);
    // [SW1-2155 후속] [INIT-DIAG] 진단 줄 — 동작 무변경(기록만). 첫 자세·init 끝마다 한 줄, 표본은 INITIAL 동안만.
    void logFirstPoseDiag(
        double t, const std::vector<pair<double, pair<Eigen::Vector3d, Eigen::Vector3d>>> &imu_vector);
    void logInitEndDiag(const char *path);
    void feedInitDiag(double t, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr);
    // [SW1-2155 고칠 방법 3] IMU 표본 시각 t_imu 의 바퀴 속도(max(|v|,|ω|)). 비트가 꺼져 있으면 '지금' 값
    //   last_wheel_speed_ 그대로, 켜져 있으면 버퍼에서 꺼내고 못 찾으면 '지금' 값으로 물러선다.
    double wheelSpeedAt(double t_imu, int bit);
    // z 앵커 계승 판정에 쓰는 '앵커 뒤 바퀴 병진 있음' — 비트 8 이고 바퀴를 받아 본 적 있으면 프레임 시각 깃발
    bool zAnchorWheelMoved() const;
    // 비트 8: 직전 처리 프레임 ~ 이 프레임(바퀴 시각 cur_fw) 사이 바퀴 병진을 물어 프레임 시각 깃발을 세운다
    void updateZAnchorFrameWheel(double cur_fw);
    void logSessionEndDiag(double stamp);  // 재부팅 캡처 직전 — 세션 안 방향 흐름(읽기만)
    // 발행단 합성: published = T_seed ∘ session (seed_active_ 아니면 무변경)
    void seedTransform(Eigen::Vector3d &p, Eigen::Matrix3d &R) const;
    // [SW1-1866 vins-output-map-anchor] 발행단 종합 변환: 출력 핀 ∘ T_seed ∘ session.
    //   핀 미수신/비활성 시 seedTransform과 동일(우아한 퇴화).
    void displayTransform(Eigen::Vector3d &p, Eigen::Matrix3d &R) const;
    void setMapOdomPin(double x, double y, double z, double yaw);  // nodelet static TF 수신
    void snapshotOutputAnchor();  // init 완료(비시드) — 새 세션이므로 표시 앵커 재캡처 요청
    // [SW1-1866 08-09] 표시 앵커 1회 캡처 — 핀과 세션 pose가 '동시에' 유효한 시점에
    //   T_display = W ∘ S⁻¹ 를 확정한다. 추정기 스레드에서만 호출(세션 pose 정합).
    void maybeCaptureDisplayAnchor();

    bool staticInitialAlignWithDepth();

    void updateLatestStates();

    Matrix3d predictMotion(double t0, double t1);

    void inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity);
    // [SW1-2155 E-2] 밀림 문 한 걸음 — inputIMU 안에서만 부른다(IMU 콜백 스레드). image_cut = 지금 영상 문이 닫힘.
    void stepHfLagGate(double t, double lag, bool image_cut);

    void predict(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity);

    bool IMUAvailable(double t);

    bool initialStructureWithDepth();
    void movingConsistencyCheck(set<int> &removeIndex);

    double reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                             Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj,
                             double depth, Vector3d &uvi, Vector3d &uvj);
    double reprojectionError3D(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                               Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj,
                               double depth, Vector3d &uvi, Vector3d &uvj);

    bool
    getIMUInterval(double t0, double t1,
                   std::vector<pair<double, pair<Eigen::Vector3d, Eigen::Vector3d>>> &imu_vector);
    void
    initFirstIMUPose(std::vector<pair<double, pair<Eigen::Vector3d, Eigen::Vector3d>>> &imu_vector);

    // ===== Wheel (VIW-Fusion 휠 factor 이식, SW1-1829) =====
    void inputWheel(double t, const Vector3d &linearVelocity, const Vector3d &angularVelocity);
    void processWheel(double t, double dt, const Vector3d &linear_velocity,
                      const Vector3d &angular_velocity);
    bool WheelAvailable(double t);
    bool getWheelInterval(double t0, double t1,
                          std::vector<pair<double, pair<Eigen::Vector3d, Eigen::Vector3d>>> &wheel_vector);

    // ===== [SW1-1837] 이벤트 게이팅 (Phase 1: 다리각) =====
    void inputLegState(double t, double theta_l, double theta_r);  // joint_states 실측
    void inputLegCommand(double t, double target, bool left);      // 위치 명령(선행 트리거)
    // factor skip 판정. extend_forced_sec>0 은 [SW1-1922] STILL-DRIFT 전용(강제 종료 구간 끝 연장)
    bool isLegGated(double t0, double t1, double extend_forced_sec = 0.0);

    // ===== [SW1-1837] 정지 시 중력 재정렬 v2: 창 전체 자세 보정 (use_gravity_align: 2) =====
    void gravityRealignWindow();  // optimization() 직후 호출 — 정지 확정 시 1회 ΔR 일괄 보정
    void gaugeSlideGuard();       // [SW1-1866] optimization() 직후 호출 — 게이지 슬라이드
                                  //   (동적 장애물 폭주, yaw·병진) 검출·역변환

    enum SolverFlag
    {
        INITIAL,
        NON_LINEAR
    };

    enum MarginalizationFlag
    {
        MARGIN_OLD        = 0,
        MARGIN_SECOND_NEW = 1
    };
    bool           openExEstimation;
    FeatureTracker featureTracker;

    SolverFlag          solver_flag;
    MarginalizationFlag marginalization_flag;
    Vector3d            g;
    // extrinsic
    Matrix3d ric[NUM_OF_CAM];
    Vector3d tic[NUM_OF_CAM];

    // VIO state vector
    Vector3d Ps[(WINDOW_SIZE + 1)];
    Vector3d Vs[(WINDOW_SIZE + 1)];
    Matrix3d Rs[(WINDOW_SIZE + 1)];
    Vector3d Bas[(WINDOW_SIZE + 1)];
    Vector3d Bgs[(WINDOW_SIZE + 1)];
    double   td{};

    Matrix3d back_R0, last_R, last_R0;
    Vector3d back_P0, last_P, last_P0;
    double Headers[(WINDOW_SIZE + 1)];

    // [SW1-1837] 중력 재정렬 v2 상태 — 명시 초기화 필수(latest_Bg 미초기화 사고의 교훈)
    bool     grav_realign_done{false};                         // 정지당 1회 발동 래치
    Vector3d ba_at_realign{Vector3d::Zero()};                  // 보정 시점 Ba (관문 ④: 재수렴 관찰용)
    double   grav_realign_last_t{-1.0e18};                     // 마지막 발동 시각 (쿨다운 판정용)

    // [SW1-1837] 고속 회전 비전 게이팅 — skip한 관측 수(A/B 진단 로그용)
    long     yaw_gated_obs_{0};

    // [SW1-1889] depth 채택 프로브 — 환경변수 VINS_DEPTH_ADOPT_LOG=<파일> 일 때만 활성(기본 off).
    //   최적화마다 depth 고정 채택 특징 수(S)와 처음 채택된 특징의 관측(A/O)을 파일로 남긴다.
    depth_adopt_probe::Logger depth_adopt_log_{
        std::getenv("VINS_DEPTH_ADOPT_LOG") ? std::getenv("VINS_DEPTH_ADOPT_LOG") : ""};

    // [SW1-1866] 게이지 슬라이드 가드 상태 — 직전 solve의 최신 프레임 스탬프/yaw/위치
    double   yaw_guard_prev_stamp_{-1.0};
    double   yaw_guard_prev_yaw_deg_{0.0};
    Vector3d yaw_guard_prev_pos_{Vector3d::Zero()};
    long     yaw_guard_trigger_cnt_{0};
    long     preint_cap_force_cnt_{0};  // [SW1-1883 후속] 슬롯 상한 강제 키프레임 누적 횟수(진단)
    double   preint_cap_last_warn_t_{-1.0};
    int      yaw_guard_consec_{0};      // 연속 발동 solve 수 — 오염 지속 판정(절제 트리거)
    double   yaw_guard_last_warn_t_{-1.0e18};
    int      guard_amputate_streak_{0};      // 정화(무이상 solve) 없는 연속 절제 횟수
    bool     guard_escalation_fire_{false};  // 연속 절제 상한 도달 → failureDetection이 조기 재초기화
    std::string guard_escalation_cause_;     // [SW1-2155 E-6] 위 플래그를 세운 원인 문구(재부팅 줄에 붙임)
    // [SW1-2155 E-1] 재시작 뒤 버린 묵은 프레임 세기 — 뒷단 스레드 전용. clearState 에서 지우지 않는다
    //   (버리는 도중 재시작이 또 와도 한 요약으로 이어 센다).
    stale_frame_gate::DropTally stale_drop_tally_;

    // [SW1-1866] 정지 창 누적 변위 가드 상태 — 앵커는 정지 연속 확인 후 래치
    int      still_cum_streak_{0};                    // 연속 정지 확정 solve 수
    bool     still_cum_valid_{false};                 // 앵커 래치 여부
    Vector3d still_cum_anchor_{Vector3d::Zero()};     // 정지 창 기준 위치
    long     still_cum_trigger_cnt_{0};
    double   still_cum_last_warn_t_{-1.0e18};

    // [SW1-1866 07-31] 정지 z 래칫 가드 상태 — 앵커는 정지 창 간 '계승'
    //   (휠 병진 없음 + 다리각 복귀 시. 재래치만 하면 이벤트 중 z 스텝이 구워짐)
    double   still_cum_z_anchor_{0.0};
    bool     still_cum_z_valid_{false};
    bool     anchor_history_valid_{false};   // 이전 정지 창 앵커 실존(계승 후보) 여부
    double   anchor_yaw_deg_{0.0};           // 앵커 시점 VINS yaw(진단용 — 판정엔 미사용)
    double   anchor_net_yaw_rad_{0.0};       // 앵커 이후 물리 순회전(gyro-Bg 적분) — xy 계승 판정
    double   z_anchor_leg_l_{0.0}, z_anchor_leg_r_{0.0};  // 앵커 시점 다리각(계승 판정 기준)
    long     still_cum_z_trigger_cnt_{0};
    double   still_cum_z_last_warn_t_{-1.0e18};

    // [SW1-1866 08-04] 정지 yaw 래칫 가드 상태 — 앵커는 매 정지 창 신규(주행 중 실회전
    //   탓에 창 간 계승 불가 — z와 다른 점). 물리 회전 판정은 raw gyro 적분 −
    //   정지 실측 bias(rest 중앙값)×경과시간 — Bgs 기반이면 잠금 잔차가 슬라이드의
    //   원인이자 기준이 되는 자기참조로 가드가 무력화됨([YAW-DEV] 진단 실증). raw
    //   적분은 창 중간 재잠금(Bgs 교체)에도 불변.
    double   still_cum_yaw_anchor_deg_{0.0};
    double   still_cum_yaw_raw_net_rad_{0.0};  // 래치 이후 raw gyro z 적분(bias 미차감)
    double   still_cum_yaw_elapsed_{0.0};      // 래치 이후 경과시간(rest 중앙값 차감용)
    long     still_cum_yaw_trigger_cnt_{0};
    double   still_cum_yaw_last_warn_t_{-1.0e18};
    std::atomic<bool>   z_anchor_wheel_moved_{false};     // 앵커 이후 휠 병진 발생 → 계승 차단
    std::atomic<double> latest_leg_l_{0.0}, latest_leg_r_{0.0};  // 최신 다리각(inputLegState)
    std::atomic<bool>   latest_leg_valid_{false};

    // [SW1-1866] init/출발 워밍업 게이트 — 정지·다리 안정 실증+표본 축적 전 init 보류
    //   (판정 로직은 warmup_init_gate.h, 배선은 processIMU 표본 공급 + processImage 관문)
    warmup_init_gate::Gate warmup_gate_;
    // [SW1-2304] 쉬기에서 깬 세션의 문지기 엄격 모드 — imu_still 창·원자 요청·까닭 태그
    rest_pause::ImuStillWindow imu_still_window_;
    std::atomic<bool>   rest_strict_request_{false};
    std::atomic<double> rest_strict_now_{0.0};
    std::atomic<bool>   rest_wake_pending_{false};
    std::atomic<double> rest_wake_t_{0.0};         // 깬 자료 시각
    std::atomic<double> rest_wake_steady_s_{0.0};  // 깬 벽(steady) 시각
    std::atomic<int>     lift_info_{static_cast<int>(rest_pause::LiftInfo::kUnknown)};
    std::atomic<int64_t> lift_recv_ns_{0};         // 마지막 들림 수신 steady ns (0 = 받은 적 없음)
    // [SW1-2304] 들림 보류 로그 가장자리 — 백엔드 스레드 전용(processIMU·processImage)
    bool rest_lift_hold_prev_{false};
    bool rest_lift_cap_prev_{false};
    std::string         seed_reason_tag_;
    std::atomic<bool> leg_gate_active_now_{false};  // 다리 이벤트 진행 중(게이트 표본 입력, inputLegState 갱신)
    bool warmup_fallback_logged_{false};   // 저신뢰(폴백) init 경고 1회
    bool warmup_realign_logged_{false};    // 폴백 후 재정렬 기회 신호 1회(v1=로그만)
    // [SW1-2155 후속] [INIT-DIAG] 진단 상태 — 누적기·첫자세 시각은 clearState 에서 비우고, 세션 번호는
    //   프로세스 수명 동안 센다(재부팅 횟수와 줄을 잇기 위해).
    init_motion_diag::Accumulator init_motion_diag_;
    int             init_diag_session_{0};        // 첫 자세를 잡은 횟수(1 = 기동)
    double          init_diag_first_t_{-1.0};     // 이 세션 첫자세 프레임 시각(<0 = 아직)
    Eigen::Vector3d init_diag_first_acc_{Eigen::Vector3d::Zero()};  // initFirstIMUPose 가 구한 평균 가속도
    bool            init_diag_end_valid_{false};  // 이 세션 init 이 끝났나(세션끝 줄용)
    double          init_diag_end_yaw_{0.0};      // init 끝 프레임 yaw [rad] — clean_yaw_ 와 같은 식
    double          init_diag_end_acc_{0.0};      // init 끝 프레임 다리 누적기 값 — clean_bridge_ 와 같은 규약

    // [SW1-1866 reboot-pose-seed] 재초기화 pose 시드 계승 (수학=utility/reboot_seed.h)
    //   ── T_seed(발행 합성 오프셋)와 다리 적분·캡처 스냅샷은 clearState에서 지우지
    //   않는다(Q6: 상태 수명 > 세션 수명이 존재 이유). 시드 '재료'(정화 pose·앵커
    //   래치 시각·첫 절제 시각)는 세션 스코프라 clearState에서 리셋한다 — 캡처가
    //   clearState보다 먼저 실행되므로(processImage failure 경로) 안전.
    bool     seed_active_{false};                       // T_seed 합성 on (발행단)
    Eigen::Matrix3d seed_R_{Eigen::Matrix3d::Identity()};  // T_seed 회전(yaw only)
    Eigen::Vector3d seed_P_{Eigen::Vector3d::Zero()};      // T_seed 병진
    bool     seed_pending_{false};       // 캡처됨, 재init 완료 시 다리 얹어 확정 대기
    Eigen::Vector3d seed_cap_P_{Eigen::Vector3d::Zero()};  // 캡처된 시드 pose(발행 프레임)
    double   seed_cap_yaw_{0.0};
    double   seed_cap_gyro_yaw_{0.0};    // 캡처 시점 다리 적분 스냅샷
    double   seed_cap_wheel_x_{0.0}, seed_cap_wheel_y_{0.0}, seed_cap_wheel_yaw_{0.0};
    double   bridge_gyro_yaw_rad_{0.0};  // raw gyro z 상시 적분(리셋 금지 — 옛 다리 yaw, align 0 전용)
    long     seed_apply_cnt_{0};         // 텔레메트리
    // [SW1-1936 bridge-align] 다리를 '시드 자세 시각 → 확정'으로 얹기 위한 상태.
    //   누적기·bias 스냅샷은 clearState 에서 지우지 않는다(Q6: 캡처→clearState→재init 관통).
    //   재료 스냅샷(anchor/clean)은 재료와 같은 시점에 함께 갱신 — 재료가 clearState 로
    //   무효화되면(anchor_history_valid_=false·clean_pose_t_=-1) 선택 자체가 안 돼 stale 읽기 없음.
    reboot_seed::MotionGatedYaw seed_motion_yaw_;  // 운동 구간만 적분한 다리 yaw
    double   seed_bias_z_{0.0};          // 정지 실측 z bias 스냅샷(bgz_rest_ ready 때 갱신, 없으면 0)
    int      seed_bias_cnt_{0};          // 스냅샷 갱신 주기 카운터(IMU 표본 수)
    reboot_seed::BridgeSnap anchor_bridge_;  // 앵커 xy 가 새로 잡힌 순간(계승 재래치엔 불변)
    reboot_seed::BridgeSnap clean_bridge_;   // 정화 pose 저장 순간
    bool     seed_cap_align_{false};     // 이번 캡처가 bridge-align 방식인가(확정 때 같은 누적기 사용)
    double   seed_cap_bridge_t_{-1.0};   // 다리 시작 시각(진단)
    // [SW1-1938 bridge-origin] 다리 끝을 '새 세션 원점 시각'에 맞추기 위한 상태.
    //   누적기·휠 이력은 clearState 를 관통한다(다리 상태와 같은 수명). 원점 시각은 세션 스코프라
    //   clearState 에서 지우고, 새 세션의 첫 프레임(static init)·초기화 성공(동적)에서 다시 잡는다.
    reboot_seed::TimedSeedYaw      seed_timed_yaw_;   // 표본 시각 기준 다리 yaw(이력 포함)
    reboot_seed::FrameWheelHistory seed_wheel_hist_;  // 프레임별 휠 pose 이력
    double   seed_origin_t_{-1.0};       // 새 세션 yaw 원점 시각(IMU 시계, <0 = 모름)
    bool     seed_cap_origin_{false};    // 이번 캡처가 bridge-origin 방식인가(캡처 때 고정)
    int      seed_disc_n_{0};            // 마지막 재부팅 때 비우기 전에 누적기에 먹인 표본 수(진단)
    double   seed_disc_dyaw_{0.0};       // 그 표본들의 회전(진단)
    double   seed_frame_yaw_{0.0};       // 현재 프레임 시각(curTime)의 누적기 값 — 다리 시작 스냅샷을 끝(원점 보간)과
                                         //   같은 규약으로(처리 순간 value() 는 lookahead 표본 1개만큼 앞선다)
    // 다리 누적기 현재값 — bridge-origin 이면 표본 시각 기준 누적기, 아니면 SW1-1936 누적기
    double seedBridgeYawNow() const;
    // [SW1-1866 vins-output-map-anchor] 출력 map 핀 — 표시 전용, 추정기 무접촉.
    //   published = T(map→odom)[GT 스크립트 1회 핀, static TF 수신] ∘
    //               T(odom←세션)[init 순간 휠 pose 스냅샷 — 부팅 정렬 가정 불요] ∘ ...
    //   스냅샷은 seed 비활성 init에서만 갱신(시드 계승 시 원 세션 프레임 유지).
    std::atomic<bool> map_odom_pin_valid_{false};
    double   map_odom_x_{0.0}, map_odom_y_{0.0}, map_odom_z_{0.0}, map_odom_yaw_{0.0};
    mutable bool map_pin_wait_logged_{false};  // 핀 미수신 1회 알림
    // [SW1-1866 08-09 output-anchor-time-consistency] 단일 표시 변환.
    //   구 구현은 T(odom←세션)을 init 순간에, 핀을 첫 태그 검출 순간에 캡처해 놓고
    //   동시각인 양 곱해, 두 시각 사이 휠 드리프트가 영구 오프셋으로 굳었다(실기 실측
    //   핀 init+24초 세션에서 궤적 통째 회전). 이제 '둘 다 유효한 첫 시점'에 1회 확정.
    //   재init(시드 비활성)이면 세션 프레임이 새로 생기므로 재캡처한다.
    bool            display_anchor_valid_{false};
    double          disp_yaw_{0.0};
    Eigen::Vector3d disp_t_{Eigen::Vector3d::Zero()};
    // 시드 재료(세션 스코프 — clearState 리셋)
    double   clean_pose_t_{-1.0};        // 마지막 정화 solve 시각 (2순위 시드)
    Eigen::Vector3d clean_P_{Eigen::Vector3d::Zero()};
    double   clean_yaw_{0.0};
    double   anchor_latch_t_{-1.0};      // 앵커 래치 시각 (1순위 Q4 자격 판정)

    // [SW1-1866 08-11] 정지 중 발산 가드 상태 — (시각, VINS pose, 휠 xy, 휠 yaw[deg]) 이력.
    //   휠 xy·yaw는 '지속 정지' 판정용(외부 센서라 VIO 오염에 면역), VINS pose는 창 변위용.
    //   yaw가 필요한 이유: 제자리 회전은 휠 병진이 0이라 병진만 보면 통과하는데, Ps는 IMU
    //   위치라 레버암(0.1056m)만큼 원호로 실제 이동한다(dv1_r1서 5회 과발동으로 실증).
    //   보관 길이는 STILL_CHECK_DURATION_SEC 기준이라 수십 표본 규모(비용 무시 가능).
    std::deque<std::tuple<double, Eigen::Vector3d, Eigen::Vector2d, double>> still_drift_hist_;
    int      still_drift_consec_{0};             // 연속 초과 solve 수
    // [08-12] 가드가 이탈을 처음 감지한 창의 **시작** 시각. 시드 분기 선택자가
    //   '무절제=건강'으로 오판하지 않게 하는 오염 실증이다(절제 시각과 같은 수명:
    //   정화 solve에서 해제). -1 = 실증 없음.
    double   still_drift_first_t_{-1.0};
    double   amputate_first_t_{-1.0};    // 현 에피소드 첫 절제 시각
    // 휠 odom 최신 pose (외부 노드라 reboot 무관 연속 — 다리 병진 소스, 콜백 갱신)
    std::atomic<double> latest_wheel_x_{0.0}, latest_wheel_y_{0.0}, latest_wheel_yaw_{0.0};

    // [SW1-1837] Bg_z 잠금 상태 — 상태 기반 발동 추적기·정지 실측·재잠금(온도 표류 추종)
    bool               bgz_locked_{false};
    bgz_lock::Tracker  bgz_lock_tracker_;
    bgz_lock::RestBias bgz_rest_;                // 정지 중 원시 gyro z 중앙값(직접 물리 관측)
    double             bgz_rest_t_{0.0};         // 실측 표본용 dt 누적 의사시간(processIMU)
    std::atomic<double> last_wheel_speed_{0.0};  // 최근 휠 twist 크기 — 준정지(느린 잔여
                                                 // 회전) 오인 방지용 정지 판별자(inputWheel 갱신)
    // [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 값(설계 fix_frame_wheel/DESIGN.md). 버퍼는 바퀴 콜백이 넣고
    //   clearState 에서 비우지 않는다(추정기 바깥의 연속 기록). 나머지는 판정용 상태.
    frame_time_wheel::FrameTimeWheel frame_wheel_;
    double cur_imu_t_{-1.0};                 // processIMU 가 지금 처리하는 IMU 표본 시각(processImage 루프가 세움)
    bool   z_anchor_wheel_moved_ft_{false};  // 프레임 시각 기준 '앵커 뒤 바퀴 병진 있음'(비트 8)
    double ft_prev_frame_wheel_t_{-1.0};     // 직전 처리 프레임의 바퀴 시각(헤더 + td − td_wheel), <0 = 없음
    long   ft_speed_miss_cnt_{0};            // IMU 시각 바퀴 못 찾아 '지금' 값을 쓴 횟수
    double ft_speed_miss_warn_t_{-1.0e18};   // 그 경고를 마지막으로 낸 센서 시각(분당 한 번)
    long   ft_still_skip_cnt_{0};            // 정지 경보를 쉰 횟수(프레임 시각 바퀴 없음)
    double ft_still_skip_warn_t_{-1.0e18};
    double             bgz_locked_val_{0.0};     // 현재 잠긴 값 (재잠금 괴리 판정 기준)
    double             bgz_last_relock_t_{-1.0e18};  // 마지막 재잠금 시각 (쿨다운)

    IntegrationBase *pre_integrations[(WINDOW_SIZE + 1)]{};
    Vector3d         acc_0, gyr_0;

    vector<double>   dt_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> linear_acceleration_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> angular_velocity_buf[(WINDOW_SIZE + 1)];

    // ===== Wheel preintegration 상태/버퍼 (IMU 미러) =====
    Matrix3d              rio;                       // 휠-body extrinsic 회전 (T_io)
    Vector3d              tio;                        // 휠-body extrinsic 병진
    double                sx = 1, sy = 1, sw = 1;     // 휠 intrinsic (vel x/y, yaw 스케일)
    double                td_wheel{};                 // 휠 시간오프셋
    bool                  openExWheelEstimation{};    // Step2: 온라인 휠 extrinsic 추정
    bool                  openIxEstimation{};         // Step2: 온라인 휠 intrinsic 추정
    bool                  first_wheel{};
    WheelIntegrationBase *pre_integrations_wheel[(WINDOW_SIZE + 1)]{};
    Vector3d              vel_0_wheel, gyr_0_wheel;
    vector<double>        dt_buf_wheel[(WINDOW_SIZE + 1)];
    vector<Vector3d>      linear_velocity_buf_wheel[(WINDOW_SIZE + 1)];
    vector<Vector3d>      angular_velocity_buf_wheel[(WINDOW_SIZE + 1)];
    WheelIntegrationBase *tmp_wheel_pre_integration{};

    int frame_count{};  // cl:滑动窗口中帧的数目,最大为滑窗大小
    int sum_of_back{}, sum_of_front{}, sum_of_invalid{};

    FeatureManager    f_manager;
    MotionEstimator   m_estimator;
    InitialEXRotation initial_ex_rotation;

    bool first_imu{};
    bool is_valid{};
    bool failure_occur{};

    vector<Vector3d> key_poses;
    double           initial_timestamp{};

    double para_Pose[WINDOW_SIZE + 1][SIZE_POSE]{};

    double para_SpeedBias[WINDOW_SIZE + 1][SIZE_SPEEDBIAS]{};
    double para_Feature[NUM_OF_F][SIZE_FEATURE]{};
    double para_Ex_Pose[NUM_OF_CAM][SIZE_POSE]{};
    double para_Td[1][1]{};
    // ===== Wheel 최적화 파라미터 블록 (Step1 고정 / Step2 free) =====
    double para_Ex_Pose_wheel[1][SIZE_POSE]{};   // T_io (휠 extrinsic)
    double para_Ix_sx_wheel[1][1]{};
    double para_Ix_sy_wheel[1][1]{};
    double para_Ix_sw_wheel[1][1]{};
    double para_Td_wheel[1][1]{};

    // ===== Ground-plane constraint (SW1-1837, VIW-Fusion plane_factor 이식) =====
    double          para_plane_R[1][4]{{0, 0, 0, 1}};   // 지면평면 방향 quaternion (x,y,z,w)
    double          para_plane_Z[1][1]{};               // 지면평면 높이 zpw
    Eigen::Matrix3d rpw                 = Eigen::Matrix3d::Identity();  // 평면 방향(world→plane)
    double          zpw                 = 0.0;          // 평면 높이
    bool            openPlaneEstimation = false;        // VI 초기화 완료 후 평면 추정 활성
    void            initPlane();                        // 윈도 pose 평균으로 평면 초기화

    int    find_solved[WINDOW_SIZE + 1]{};

    MarginalizationInfo *last_marginalization_info{};
    vector<double *>     last_marginalization_parameter_blocks;

    map<double, ImageFrame> all_image_frame;
    IntegrationBase        *tmp_pre_integration{};

    // relocalization variable
    bool             relocalization_info{};
    double           relo_frame_stamp{};
    double           relo_frame_index{};
    int              relo_frame_local_index{};
    vector<Vector3d> match_points;
    double           relo_Pose[SIZE_POSE]{};
    Matrix3d         drift_correct_r;
    Vector3d         drift_correct_t;
    Vector3d         prev_relo_t;
    Matrix3d         prev_relo_r;
    Vector3d         relo_relative_t;
    Quaterniond      relo_relative_q;
    double           relo_relative_yaw{};

    std::mutex m_imu, m_propagate;

    bool   init_imu{};
    double prevTime = -1;

    queue<pair<double, pair<Eigen::Vector3d, Eigen::Vector3d>>> imu_buf;

    // ===== Wheel 비동기 입력 버퍼 (inputWheel → getWheelInterval) =====
    std::mutex                            m_wheel;
    queue<pair<double, Eigen::Vector3d>>  wheelVelBuf;
    queue<pair<double, Eigen::Vector3d>>  wheelGyrBuf;
    double                                prevTime_wheel = -1, curTime_wheel{};

    // ===== [SW1-1837] 다리 이벤트 구간 마킹 (이벤트 게이팅) =====
    // 콜백 스레드(입력)와 process 스레드(optimization 판정)가 함께 접근 → mutex 필수
    std::mutex       m_leg_gate;
    LegEventDetector leg_gate;

    // [SW1-1837] ★잠복 버그 수정: Eigen 기본 생성자는 메모리를 초기화하지 않는데,
    //   latest_Bg는 VIO 초기화 완료 전에도 predictMotion()의 gyro bias로 읽힌다(estimator.cpp:2359).
    //   힙 쓰레기가 NaN 패턴이면 회전 예측 전체가 NaN → 특징 추적 전멸 → 초기화 영구 불가.
    //   (객체 레이아웃이 바뀌자 발현 — 07-13/14 재생 동결 사건의 근본 원인. 명시 초기화로 차단)
    double             latest_time{};
    Eigen::Vector3d    latest_P  = Eigen::Vector3d::Zero();
    Eigen::Quaterniond latest_Q  = Eigen::Quaterniond::Identity();
    Eigen::Vector3d    latest_V  = Eigen::Vector3d::Zero();
    Eigen::Vector3d    latest_Ba = Eigen::Vector3d::Zero();
    Eigen::Vector3d    latest_Bg = Eigen::Vector3d::Zero();
    // [SW1-1872] 예측(HF) 경로 전용 '직전 IMU 샘플'. 창 처리용 acc_0/gyr_0를 자물쇠 없이
    //   빌려 쓰던 결함 ②(doc/HF_TF_PREDICT_DEFECTS.md §4)를 VINS-Fusion 방식(전용 멤버)으로 분리.
    //   위 latest_Bg 교훈(잠복 NaN)대로 명시 초기화 필수.
    Eigen::Vector3d    latest_acc_0 = Eigen::Vector3d::Zero();
    Eigen::Vector3d    latest_gyr_0 = Eigen::Vector3d::Zero();
    bool               initFirstPoseFlag{};
};
