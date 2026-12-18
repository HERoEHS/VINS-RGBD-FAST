#include <atomic>
#include <chrono>
#include <cstdint>
#include "utility/imu_gap.h"
#include "utility/frontend_rate_limiter.h"
#include "utility/lag_cap.h"  // [SW1-2155 E-4] 밀림 상한
#include "utility/rest_slow.h"  // [SW1-2304] 충전 중 쉬기(v0.5) 저속 유지 판단
#include <limits>
#include <vector>
#include <condition_variable>
#include <cv_bridge/cv_bridge.h>
#include <map>
#include <mutex>
#include <opencv2/imgproc.hpp>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <string>
#include <thread>
#include <cassert>

#include "estimator/estimator.h"
#include "feature_tracker/feature_tracker.h"
#include "sensor_msgs/image_encodings.hpp"
#include "utility/parameters.h"
#include "utility/tic_toc.h"
#include "utility/visualization.h"

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>  // [SW1-2304] rest_mode 신호
#include <geometry_msgs/msg/point32.hpp>
#include <nav_msgs/msg/odometry.hpp>  // 휠 오도메트리 구독 (SW1-1829)
#include <sensor_msgs/msg/joint_state.hpp>  // 다리 실측 각도 구독 (이벤트 게이팅, SW1-1837)
#include <tf2_msgs/msg/tf_message.hpp>       // map→odom 핀 수신 (vins-output-map-anchor)
#include <std_msgs/msg/float64.hpp>              // 다리 위치 명령 구독 (이벤트 게이팅, SW1-1837)

class EstimatorNode : public rclcpp::Node
{
public:
    EstimatorNode() : Node("vins_estimator")
    {
        readParameters(this);
        estimator.setParameter();

        RCLCPP_WARN(get_logger(), "waiting for image, semantic and imu...");

        registerPub(this);

        // 카메라/IMU 센서는 BEST_EFFORT 로 발행된다(edie_vision, ros2 bag 동일).
        // 기본 QoS(RELIABLE) 로 구독하면 호환 불가로 메시지를 한 건도 못 받으므로
        // BEST_EFFORT + 깊은 큐(KeepLast 1000) 로 맞춘다.
        const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1000)).best_effort();

        sub_image = create_subscription<sensor_msgs::msg::Image>(
            IMAGE_TOPIC, sensor_qos,
            std::bind(&EstimatorNode::image_callback, this, std::placeholders::_1));
        sub_depth = create_subscription<sensor_msgs::msg::Image>(
            DEPTH_TOPIC, sensor_qos,
            std::bind(&EstimatorNode::depth_callback, this, std::placeholders::_1));

        if (USE_IMU)
            sub_imu = create_subscription<sensor_msgs::msg::Imu>(
                IMU_TOPIC, sensor_qos,
                std::bind(&EstimatorNode::imu_callback, this, std::placeholders::_1));

        // 휠 오도메트리 구독 (nav_msgs/Odometry, BEST_EFFORT). USE_WHEEL=0 이면 미구독
        if (USE_WHEEL)
            sub_wheel = create_subscription<nav_msgs::msg::Odometry>(
                WHEEL_TOPIC, sensor_qos,
                std::bind(&EstimatorNode::wheel_callback, this, std::placeholders::_1));

        // [SW1-1866 vins-output-map-anchor] map→odom 핀 수신 — GT 스크립트가 1회
        //   발행하는 static TF. transient_local(latched)이라 늦게 켜도 수신.
        if (USE_OUTPUT_MAP_ANCHOR)
        {
            sub_tf_static = create_subscription<tf2_msgs::msg::TFMessage>(
                "/tf_static", rclcpp::QoS(rclcpp::KeepLast(10)).transient_local(),
                [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg)
                {
                    for (const auto &tr : msg->transforms)
                    {
                        if (tr.header.frame_id == "map" && tr.child_frame_id == "odom")
                        {
                            const auto &t = tr.transform.translation;
                            const auto &q = tr.transform.rotation;
                            estimator.setMapOdomPin(
                                t.x, t.y, t.z,
                                std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                           1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
                        }
                    }
                });
        }

        // [SW1-1837] 다리 이벤트 게이팅 입력 — 실측(joint_states) + 위치 명령(선행 트리거)
        if (USE_EVENT_GATING && GATE_LEG)
        {
            sub_joint_states = create_subscription<sensor_msgs::msg::JointState>(
                LEG_STATE_TOPIC, sensor_qos,
                std::bind(&EstimatorNode::joint_states_callback, this, std::placeholders::_1));
            // 명령은 저빈도 이산 이벤트라 유실되면 안 됨 → RELIABLE(기본 QoS, depth 10)
            sub_leg_cmd_l = create_subscription<std_msgs::msg::Float64>(
                LEG_CMD_TOPIC_L, rclcpp::QoS(10),
                [this](std_msgs::msg::Float64::ConstSharedPtr m)
                { leg_cmd_callback(m, /*left=*/true); });
            sub_leg_cmd_r = create_subscription<std_msgs::msg::Float64>(
                LEG_CMD_TOPIC_R, rclcpp::QoS(10),
                [this](std_msgs::msg::Float64::ConstSharedPtr m)
                { leg_cmd_callback(m, /*left=*/false); });
        }

        sub_relo_points = create_subscription<sensor_msgs::msg::PointCloud>(
            "/pose_graph/match_points", 10,
            std::bind(&EstimatorNode::relocalization_callback, this, std::placeholders::_1));

        // [SW1-2304] 충전 중 쉬기(v0.5) — 기본 꺼짐이면 구독·타이머조차 만들지 않는다.
        if (REST_SLOW_ENABLE)
        {
            rest_decider_.setParams(rest_slow::RestDecider::Params{REST_SLOW_STALE_S,
                                                                   REST_SLOW_ENTER_HOLD_S});
            sub_rest_slow = create_subscription<std_msgs::msg::String>(
                REST_SLOW_TOPIC, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
                [this](std_msgs::msg::String::ConstSharedPtr msg)
                {
                    if (!msg) return;
                    // 콜백은 원자만 바꾼다 — 잠금을 잡으면 단일 실행기에서 IMU 콜백까지 막힌다
                    rest_msg_is_rest_.store(msg->data == "rest");
                    rest_msg_recv_ns_.store(steadyNowNs());
                });
            rest_slow_timer_ = create_wall_timer(std::chrono::milliseconds(200),
                                                 std::bind(&EstimatorNode::rest_slow_tick, this));
        }

        dura = std::chrono::milliseconds(2);

        trackThread   = std::thread(&EstimatorNode::process_tracker, this);
        processThread = std::thread(&EstimatorNode::process, this);
    }

    ~EstimatorNode()
    {
        if (trackThread.joinable())   trackThread.detach();
        if (processThread.joinable()) processThread.detach();
    }

private:
    Estimator estimator;

    std::thread trackThread, processThread;
    std::chrono::milliseconds dura;
    std::condition_variable   con_tracker;
    std::condition_variable   con_estimator;
    std::mutex                m_feature;
    std::mutex                m_backend;
    std::mutex                m_buf;
    std::mutex                m_vis;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr           sub_imu;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr         sub_wheel;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr     sub_joint_states;  // [SW1-1837]
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr         sub_tf_static;     // [vins-output-map-anchor]
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr  sub_leg_cmd_l;     // [SW1-1837]
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr  sub_leg_cmd_r;     // [SW1-1837]
    rclcpp::Subscription<sensor_msgs::msg::PointCloud>::SharedPtr     sub_relo_points;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr          sub_image;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr          sub_depth;
    // [SW1-2304] 충전 중 쉬기(v0.5) — 신호 구독·0.2 s 판단 타이머·원자 깃발
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_rest_slow;
    rclcpp::TimerBase::SharedPtr                           rest_slow_timer_;
    rest_slow::RestDecider                                 rest_decider_;
    std::atomic<bool>    want_slow_{false};
    std::atomic<bool>    rest_msg_is_rest_{false};
    std::atomic<int64_t> rest_msg_recv_ns_{0};
    std::atomic<bool>    rest_wake_awake_{false};
    std::atomic<bool>    nonlinear_now_{false};  // 백엔드가 solver_flag == NON_LINEAR 를 미러링
    std::atomic<double>  nonlinear_since_s_{0.0};  // 거울이 거짓→참이 된 steady 시각(재초기화 뒤 유예용)
    double               slow_last_admit_t_{0.0};  // 트래커 전용 — 저속 간격 문의 마지막 받은 장 시각
    std::atomic<bool>    slow_mode_{false};      // 트래커가 실제 저속 모드일 때만 참(1분 로그용)
    std::atomic<double>  rest_slow_start_steady_s_{0.0};
    double               next_rest_log_s_{0.0};  // 타이머 스레드 전용
    bool                 slow_mode_prev_{false};   // 트래커 스레드 전용
    bool                 rest_initial_logged_{false};  // 트래커 스레드 전용

    queue<sensor_msgs::msg::Image::ConstSharedPtr> img_buf;
    queue<sensor_msgs::msg::Image::ConstSharedPtr> depth_buf;
    queue<std::pair<std::pair<std_msgs::msg::Header, sensor_msgs::msg::Image::ConstSharedPtr>,
                    std::map<int, Eigen::Matrix<double, 7, 1>>>>
        feature_buf;
    queue<sensor_msgs::msg::PointCloud::ConstSharedPtr> relo_buf;
    queue<std::pair<std_msgs::msg::Header, cv::Mat>> vis_img_buf;

    bool init_feature = false;
    bool init_pub     = false;

    bool   first_image_flag = true;
    FrontendRateLimiter rate_limiter_;  // [SW1-1964] 시간 기준·받은 사진 수를 한 몸으로(restart 로만 기준 변경)
    // [SW1-1959 진단] B2 지점 도착 간격 최대값 — 트래커 스레드 전용(잠금 불필요). 동작에는 영향 없음.
    hf_image_gate::TimePoint arrival_gap_prev_{hf_image_gate::kNoImageYet};
    hf_image_gate::TimePoint arrival_gap_window_start_{hf_image_gate::kNoImageYet};
    double                   arrival_gap_max_s_{0.0};
    double last_image_time  = 0;
    // [SW1-2304] 트래커 전용 — 저속 기능이 켜져 있으면 영상 끊김(1 s) 검사는 '받아들인 장'이 아니라 '도착한 장' 기준.
    //   쉬는 동안 1초 1장이면 받아들인 간격이 약 0.67 s 라, 카메라가 0.35 s 만 빠져도 끊김으로 오인해 상태를 지운다.
    double last_seen_image_time_ = 0;
    int    pub_count        = 1;

    double last_imu_t   = 0;
    // [SW1-2155 E-4] 밀림 상한 — 뒷단 스레드 전용(잠금 불필요). 마지막 처리 프레임 헤더(td 뺌, 처음 NaN)·60 s 기록·찍을 줄 모음.
    double                                lag_cap_last_processed_t_{std::numeric_limits<double>::quiet_NaN()};
    lag_cap::Monitor                      lag_cap_mon_;
    std::vector<lag_cap::Monitor::Output> lag_cap_events_;
    std::vector<lag_cap::FrameInfo>       lag_cap_decisions_;  // 판단 줄(DEBUG)로 찍을 판단 모음
    // [SW1-1883 후속] 스탬프 간극 재시작 — 콜백 스레드에서 추정기를 비우고, 트래커 스레드 소유 플래그는
    //   원자 요청으로 넘겨 그 스레드가 스스로 리셋한다(이미지 불연속 경로와 동일 결과, 데이터 경합 없음).
    std::atomic<bool> tracker_reset_request_{false};
    long              gap_restart_cnt_{0};
    // [SW1-1964 V1] 휠 스탬프 문 — 기준 시각(옛 last_wheel_t)과 "기준 다시 잡기" 깃발.
    //   깃발 세우는 곳: 추정기 재시작 요청(콜백 스레드)·이미지 불연속(트래커 스레드) — 원자.
    //   먹는 곳: wheel_callback 에서 IMU 와 같은 계단을 탄 "기준보다 크게 과거인 첫 표본"일 때만.
    imu_gap::WheelStampGate wheel_gate_;
    // 역행 크기 문턱 — IMU 간극 상한을 재사용(같은 "계단" 정의). 가드가 꺼져 있으면(0) 1 s.
    static double wheelRebaseBackS() { return IMU_GAP_MAX_S > 0.0 ? IMU_GAP_MAX_S : 1.0; }
    // 콜백 스레드: 잠금 없이 요청만 세운다. 실제 리셋은 백엔드 스레드(consumeResetRequest)가 수행.
    void restartEstimatorOnGap(const char *src, double prev_t, double now_t, double max_gap)
    {
        gap_restart_cnt_++;
        RCLCPP_WARN(get_logger(), "[%s-GAP] Δt=%+.2fs (prev %.3f → now %.3f, 상한 %.1fs) → 추정기 재시작 요청(누적 %ld)",
                    src, now_t - prev_t, prev_t, now_t, max_gap, gap_restart_cnt_);
        estimator.reset_request_ = true;
        wheel_gate_.requestRebase();
    }
    // 백엔드 스레드: m_backend를 쥔 채 호출. 이미지 불연속 재시작과 같은 정리 + 트래커 리셋 요청.
    bool consumeResetRequest()
    {
        if (!estimator.reset_request_.load()) return false;
        // 플래그는 clearState '뒤'에 내린다 — 먼저 내리면 clearState까지의 수백 µs~ms 동안 solver_flag가 아직
        //   NON_LINEAR라 inputIMU 예측 게이트가 열려 점프 샘플 1개가 전파·발행될 수 있다(critic 지적).
        RCLCPP_WARN(get_logger(), "[GAP-RESET] restart the estimator (seed capture + clearState)");
        // failureDetection 재부팅과 동일하게 clearState '전'에 시드(앵커·정화 pose)를 캡처해 재init 착지를 계승한다.
        //   GON 1차 실측: 시드 없이 clearState만 하면 재init 착지가 직전 위치에서 0.21 m 어긋남.
        if (USE_REBOOT_POSE_SEED && estimator.solver_flag == Estimator::NON_LINEAR)
            estimator.captureRebootSeed(estimator.Headers[estimator.frame_count]);
        estimator.clearState();
        estimator.setParameter();
        setNonlinearMirror(false);  // clearState 뒤 INITIAL — 트래커가 잠금 없이 읽는 거울
        m_feature.lock();
        while (!feature_buf.empty()) feature_buf.pop();
        m_feature.unlock();
        estimator.reset_request_ = false;  // clearState 뒤 → 이후는 INITIAL이 예측 게이트를 막는다
        tracker_reset_request_ = true;
        return true;
    }

    // 해 섬 거울 쓰기 — 거짓→참 순간을 기록한다(m_backend 를 쥔 곳에서만 부름).
    void setNonlinearMirror(bool v)
    {
        if (v && !nonlinear_now_.load())
            nonlinear_since_s_.store(steadyNowS());
        nonlinear_now_.store(v);
    }

    static int64_t steadyNowNs()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    static double steadyNowS()
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    // [SW1-2304] 0.2 s 타이머 — 잠금 없이 원자만 읽어 want_slow_·까닭 갱신, 1분마다 저속 경과 로그.
    void rest_slow_tick()
    {
        const int64_t recv_ns = rest_msg_recv_ns_.load();
        const bool    has     = recv_ns > 0;
        const double  now_s   = steadyNowS();
        const bool    want    = rest_decider_.update(now_s, rest_msg_is_rest_.load(), has,
                                                     has ? recv_ns * 1e-9 : 0.0);
        // 까닭을 먼저 써야 트래커가 want_slow_ 거짓을 보고 로그를 남길 때 짝이 맞다.
        rest_wake_awake_.store(!want && rest_decider_.lastExitWasAwake());
        want_slow_.store(want);
        if (slow_mode_.load())
        {
            if (next_rest_log_s_ <= 0.0)
                next_rest_log_s_ = now_s + 60.0;
            else if (now_s >= next_rest_log_s_)
            {
                next_rest_log_s_ = now_s + 60.0;
                const double slow_s = now_s - rest_slow_start_steady_s_.load();
                RCLCPP_INFO(get_logger(), "[REST-SLOW] 저속 중 %.0f s", slow_s);
            }
        }
        else
            next_rest_log_s_ = 0.0;
    }

    // [SW1-1959 진단] 설계 §6 로봇 측정용(합격선 max < 0.8 s): bag 으로는 못 재는 트래커 큐 지연까지 포함한
    //   "영상 도착 간격"의 60 s 최대값을 INFO 로 남긴다. 프레임이 와야 찍히므로 끊긴 동안은 조용하고,
    //   복귀 뒤 첫 갱신 때 그 공백까지 포함해 나온다.
    void noteArrivalGap(hf_image_gate::TimePoint now)
    {
        static constexpr double kLogPeriodS = 60.0;
        if (arrival_gap_prev_ == hf_image_gate::kNoImageYet)
        {
            arrival_gap_prev_         = now;
            arrival_gap_window_start_ = now;
            return;
        }
        arrival_gap_max_s_ = std::max(arrival_gap_max_s_,
                                      std::chrono::duration<double>(now - arrival_gap_prev_).count());
        arrival_gap_prev_  = now;
        if (std::chrono::duration<double>(now - arrival_gap_window_start_).count() >= kLogPeriodS)
        {
            RCLCPP_INFO(get_logger(), "[HF-GATE] 최근 60 s 영상 수신 간격 최대 %.3f s", arrival_gap_max_s_);
            arrival_gap_max_s_        = 0.0;
            arrival_gap_window_start_ = now;
        }
    }

    void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr &imu_msg)
    {
        if (!imu_msg) return;
        double t = rclcpp::Time(imu_msg->header.stamp).seconds();
        const auto v = imu_gap::classify(last_imu_t, t, IMU_GAP_MAX_S);
        if (imu_gap::needsRestart(v))
            restartEstimatorOnGap("IMU", last_imu_t, t, IMU_GAP_MAX_S);  // 이 샘플부터 새로 시작
        else if (v == imu_gap::Verdict::kDisorder)
        {
            RCLCPP_WARN(get_logger(), "imu message in disorder! %f", t);
            return;
        }
        last_imu_t = t;
        Eigen::Vector3d acc(imu_msg->linear_acceleration.x,
                            imu_msg->linear_acceleration.y,
                            imu_msg->linear_acceleration.z);
        Eigen::Vector3d gyr(imu_msg->angular_velocity.x,
                            imu_msg->angular_velocity.y,
                            imu_msg->angular_velocity.z);
        estimator.inputIMU(last_imu_t, acc, gyr);
    }

    // 휠 오도메트리 콜백 — twist(속도)를 휠 preintegration 입력으로 전달 (SW1-1829)
    void wheel_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &wheel_msg)
    {
        if (!wheel_msg) return;
        double t = rclcpp::Time(wheel_msg->header.stamp).seconds();
        // [SW1-1964 V1] 시계 역행 재시작 뒤 첫 "크게 과거인" 표본이면 기준을 지우고 첫 표본으로 받는다.
        //   이게 없으면 wheel_gap_max_s=0 에서 과거 스탬프 휠이 약 N s 동안 전부 kDisorder 로 버려져
        //   재시작한 추정기가 휠을 기다리며 멈춘다(컨트롤러가 계단 직후 바로 발행할 때).
        const double prev_t  = wheel_gate_.last();
        bool         rebased = false;
        const auto   v       = wheel_gate_.check(t, last_imu_t, WHEEL_GAP_MAX_S, wheelRebaseBackS(), &rebased);
        if (rebased)
            RCLCPP_WARN(get_logger(), "[WHEEL-REBASE] 시계 역행 뒤 첫 휠 표본 — 기준 %.3f → %.3f 로 다시 잡음",
                        prev_t, t);
        const bool gap_restart = imu_gap::needsRestart(v);
        if (gap_restart)
            restartEstimatorOnGap("WHEEL", prev_t, t, WHEEL_GAP_MAX_S);
        else if (v == imu_gap::Verdict::kDisorder)
        {
            RCLCPP_WARN(get_logger(), "wheel message in disorder! %f", t);
            return;
        }
        wheel_gate_.accept(t);
        // odom.twist: 로봇 본체(또는 odom child) 기준 선속도/각속도
        Eigen::Vector3d vel(wheel_msg->twist.twist.linear.x,
                            wheel_msg->twist.twist.linear.y,
                            wheel_msg->twist.twist.linear.z);
        Eigen::Vector3d gyr(wheel_msg->twist.twist.angular.x,
                            wheel_msg->twist.twist.angular.y,
                            wheel_msg->twist.twist.angular.z);
        const auto  &p   = wheel_msg->pose.pose.position;
        const auto  &q   = wheel_msg->pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        // [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 버퍼 — inputWheel 보다 먼저 넣는다. 그러면 추정기가 이 표본을
        //   기다려 받았을 때 버퍼에도 있어 가드 길의 kHold 가 거의 안 생긴다. 비트 0 에서도 넣는다(판정·로그 무변경).
        //   기준 다시 잡기·WHEEL 틈 재시작이면 옛 시간축 이력을 지운 뒤 넣는다.
        frame_time_wheel::pushAfterGate(estimator.frame_wheel_, rebased, gap_restart, t, p.x, p.y, yaw,
                                        std::max(vel.norm(), gyr.norm()), vel.norm());
        estimator.inputWheel(t, vel, gyr);
        // [reboot-pose-seed] 휠 odom pose 최신값 — 재초기화 다리(bridge) 병진 소스.
        //   휠 odom은 VINS reboot와 무관한 외부 적분이라 캡처~재init 사이 연속.
        estimator.latest_wheel_x_.store(p.x);
        estimator.latest_wheel_y_.store(p.y);
        estimator.latest_wheel_yaw_.store(yaw);
    }

    // [SW1-1837] 다리 실측 각도 콜백 — 관절명으로 다리 두 개만 추출해 이벤트 detector에 전달.
    //   관절명은 EDIE URDF 고정값(left/right_leg_joint).
    void joint_states_callback(const sensor_msgs::msg::JointState::ConstSharedPtr &msg)
    {
        if (!msg) return;
        double t = rclcpp::Time(msg->header.stamp).seconds();
        double th_l = 0.0, th_r = 0.0;
        bool   has_l = false, has_r = false;
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); i++)
        {
            if (msg->name[i] == "left_leg_joint")       { th_l = msg->position[i]; has_l = true; }
            else if (msg->name[i] == "right_leg_joint") { th_r = msg->position[i]; has_r = true; }
        }
        if (has_l && has_r)
            estimator.inputLegState(t, th_l, th_r);
    }

    // [SW1-1837] 다리 위치 명령 콜백 — PassthroughController의 DataType=std_msgs/Float64(스칼라).
    //   stamp가 없는 메시지라 노드 시각 사용 (use_sim_time:=true면 bag 재생 시각과 일치).
    void leg_cmd_callback(const std_msgs::msg::Float64::ConstSharedPtr &msg, bool left)
    {
        if (!msg) return;
        estimator.inputLegCommand(this->get_clock()->now().seconds(), msg->data, left);
    }

    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &color_msg)
    {
        m_buf.lock();
        img_buf.emplace(color_msg);
        m_buf.unlock();
        con_tracker.notify_one();
    }

    void depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg)
    {
        m_buf.lock();
        depth_buf.emplace(depth_msg);
        m_buf.unlock();
        con_tracker.notify_one();
    }

    void relocalization_callback(const sensor_msgs::msg::PointCloud::ConstSharedPtr &points_msg)
    {
        m_buf.lock();
        relo_buf.push(points_msg);
        m_buf.unlock();
    }

    void visualizeFeatureFilter(const std::map<int, Eigen::Matrix<double, 7, 1>> &features,
                                double feature_time)
    {
        cv::Mat vis_img;
        m_vis.lock();
        while (!vis_img_buf.empty())
        {
            double buf_stamp = rclcpp::Time(vis_img_buf.front().first.stamp).seconds();
            if (buf_stamp == feature_time)
            {
                vis_img = vis_img_buf.front().second;
                vis_img_buf.pop();
                break;
            }
            else if (buf_stamp < feature_time)
                vis_img_buf.pop();
            else
            {
                m_vis.unlock();
                return;
            }
        }
        m_vis.unlock();

        for (auto &feature : features)
            cv::circle(vis_img, cv::Point(feature.second[3], feature.second[4]), 5,
                       cv::Scalar(0, 255, 255), 2);
        pubTrackImg(vis_img);
    }

    [[noreturn]] void process_tracker()
    {
        while (1)
        {
            {
                sensor_msgs::msg::Image::ConstSharedPtr color_msg = nullptr;
                sensor_msgs::msg::Image::ConstSharedPtr depth_msg = nullptr;

                std::unique_lock<std::mutex> locker(m_buf);
                while (img_buf.empty() || depth_buf.empty())
                    con_tracker.wait(locker);

                double time_color = rclcpp::Time(img_buf.front()->header.stamp).seconds();
                double time_depth = rclcpp::Time(depth_buf.front()->header.stamp).seconds();

                if (time_color < time_depth - 0.003)
                {
                    img_buf.pop();
                    RCLCPP_DEBUG(get_logger(), "throw color");
                }
                else if (time_color > time_depth + 0.003)
                {
                    depth_buf.pop();
                    RCLCPP_DEBUG(get_logger(), "throw depth");
                }
                else
                {
                    color_msg = img_buf.front(); img_buf.pop();
                    depth_msg = depth_buf.front(); depth_buf.pop();
                }
                locker.unlock();

                if (color_msg == nullptr || depth_msg == nullptr)
                {
                    RCLCPP_DEBUG(get_logger(), "time_color = %f, time_depth = %f", time_color, time_depth);
                    continue;
                }

                // [SW1-1883 후속] 스탬프 간극 재시작 요청 소비 — 이미지 불연속과 같은 트래커 리셋
                if (tracker_reset_request_.exchange(false))
                {
                    RCLCPP_WARN(get_logger(), "스탬프 간극 재시작 → reset the feature tracker!");
                    first_image_flag = true;
                    last_image_time  = 0;
                    last_seen_image_time_ = 0;
                    pub_count        = 1;
                }
                if (first_image_flag)
                {
                    first_image_flag = false;
                    // [SW1-1964] 속도 제한기의 받은 사진 수도 시간 기준과 함께 0 으로(restart) — 예전엔 기준 시각만
                    //   새로 잡아 재시작 직후 "받은 수 / (아주 짧은 시간)" 이 FRONTEND_FREQ 를 넘어 모든 프레임을
                    //   건너뛰고, 1 s 뒤 image discontinue 로 또 재시작하는 고리에 빠졌다(재생 109 회, .251 10-11 실기
                    //   로그에 같은 모양 75 회 — 원인 미확정). 영상 불연속·IMU/휠 간극(tracker_reset_request_) 두 재시작
                    //   경로 모두 이 블록을 지난다. upstream 0e8856b(제한기 도입)부터의 누락.
                    rate_limiter_.restart(time_color);
                    last_image_time = time_color;
                    last_seen_image_time_ = time_color;
                    continue;
                }

                const double disc_ref = REST_SLOW_ENABLE ? last_seen_image_time_ : last_image_time;
                if (time_color - disc_ref > 1.0 || time_color < disc_ref)
                {
                    RCLCPP_WARN(get_logger(), "image discontinue! reset the feature tracker!");
                    first_image_flag = true;
                    last_image_time  = 0;
                    last_seen_image_time_ = 0;
                    pub_count        = 1;

                    RCLCPP_WARN(get_logger(), "restart the estimator!");
                    m_feature.lock();
                    while (!feature_buf.empty()) feature_buf.pop();
                    m_feature.unlock();
                    m_backend.lock();
                    // [SW1-1959 B5] 이 경로에도 시드(직전 위치 물려주기) — 없으면 재시작 뒤 좌표가 어긋난다
                    //   (:190 GAP-RESET 경로 실측 0.21 m). 재생 시험 결과가 나쁘면 이 두 줄만 뺀다.
                    if (USE_REBOOT_POSE_SEED && estimator.solver_flag == Estimator::NON_LINEAR)
                        estimator.captureRebootSeed(estimator.Headers[estimator.frame_count]);
                    estimator.clearState();
                    estimator.setParameter();
                    setNonlinearMirror(false);  // clearState 뒤 INITIAL — 트래커가 잠금 없이 읽는 거울
                    m_backend.unlock();
                    last_imu_t = 0;
                    // [SW1-1964 V1] 영상 불연속(앞·뒤) — 휠 역행이 뒤따를 때만 깃발이 쓰인다
                    wheel_gate_.requestRebase();
                    continue;
                }

                // [SW1-1959 도킹 위치 나이] 불연속 검사를 통과한 프레임만 "살아 있음"으로 센다. 복귀 첫 프레임(위 재시작)과
                //   둘째(first_image_flag)는 갱신하지 않아 clearState 전까지 낡은 값이 발행을 막는다. 제한기 앞이라
                //   건너뛴 프레임도 센다(건너뛰었다고 카메라가 죽은 건 아니다).
                if (REST_SLOW_ENABLE)
                    last_seen_image_time_ = time_color;
                const hf_image_gate::TimePoint arrival_now = hf_image_gate::Clock::now();
                estimator.last_image_arrival_.store(arrival_now);
                noteArrivalGap(arrival_now);

                if (REST_SLOW_ENABLE)
                {
                    const bool want_slow = want_slow_.load();
                    const bool nonlinear = nonlinear_now_.load();
                    const bool slow      = rest_slow::RestSlowWanted(
                        true, want_slow, nonlinear, steadyNowS() - nonlinear_since_s_.load(),
                        REST_SLOW_INIT_GRACE_S);
                    if (want_slow && !nonlinear)
                    {
                        if (!rest_initial_logged_)
                        {
                            rest_initial_logged_ = true;
                            RCLCPP_INFO(get_logger(), "[REST-SLOW] 해 없음 — 평소 주기");
                        }
                    }
                    else
                        rest_initial_logged_ = false;
                    // 모드 바뀜 순간 평균식 제한기 기준을 새로 잡고(평소 주기로 돌아올 때 몰림 방지) 이 프레임은 버린다.
                    if (slow != slow_mode_prev_)
                    {
                        if (slow)
                        {
                            rest_slow_start_steady_s_.store(steadyNowS());
                            RCLCPP_INFO(get_logger(), "[REST-SLOW] 저속 시작 %.2f Hz", REST_SLOW_HZ);
                        }
                        else
                        {
                            // 쉬기는 그대로인데 해가 내려가 끝났으면(VINS 스스로 재부팅) 까닭 = reinit
                            const char *why = want_slow ? "reinit"
                                                        : (rest_wake_awake_.load() ? "awake" : "stale");
                            RCLCPP_INFO(get_logger(), "[REST-SLOW] 저속 끝 쉰 %.1f s 까닭=%s",
                                        steadyNowS() - rest_slow_start_steady_s_.load(), why);
                        }
                        slow_mode_prev_ = slow;
                        slow_mode_.store(slow);
                        rate_limiter_.restart(time_color);
                        pub_count          = 0;
                        slow_last_admit_t_ = 0.0;
                        continue;
                    }
                    if (slow)
                    {
                        // 저속은 간격 문 — 평균식 제한기는 1.0 이 실제 1.5 장/s 이고, 특징 0 개 장의 restart 에 풀린다.
                        if (!rest_slow::SlowIntervalAdmit(time_color, slow_last_admit_t_, REST_SLOW_HZ))
                            continue;
                        slow_last_admit_t_ = time_color;
                    }
                    else if (!rate_limiter_.admit(time_color, FRONTEND_FREQ))
                    {
                        RCLCPP_DEBUG(get_logger(), "Skip this frame.%f", rate_limiter_.rate(time_color));
                        continue;
                    }
                }
                else if (!rate_limiter_.admit(time_color, FRONTEND_FREQ))
                {
                    RCLCPP_DEBUG(get_logger(), "Skip this frame.%f", rate_limiter_.rate(time_color));
                    continue;
                }

                if (round(1.0 * pub_count / (time_color - rate_limiter_.firstTime())) <= FREQ)
                {
                    PUB_THIS_FRAME = true;
                    if (abs(1.0 * pub_count / (time_color - rate_limiter_.firstTime()) - FREQ) < 0.01 * FREQ)
                    {
                        rate_limiter_.restart(time_color);
                        pub_count = 0;
                    }
                }
                else
                    PUB_THIS_FRAME = false;

                TicToc t_r;
                cv_bridge::CvImageConstPtr ptr;
                if (color_msg->encoding == "8UC1")
                {
                    sensor_msgs::msg::Image img;
                    img.header       = color_msg->header;
                    img.height       = color_msg->height;
                    img.width        = color_msg->width;
                    img.is_bigendian = color_msg->is_bigendian;
                    img.step         = color_msg->step;
                    img.data         = color_msg->data;
                    img.encoding     = "mono8";
                    ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
                }
                else
                    ptr = cv_bridge::toCvCopy(color_msg, sensor_msgs::image_encodings::MONO8);

                if (USE_IMU)
                {
                    Eigen::Matrix3d &&relative_R =
                        estimator.predictMotion(last_image_time, time_color + estimator.td);
                    estimator.featureTracker.readImage(ptr->image, time_color, relative_R);
                }
                else
                    estimator.featureTracker.readImage(ptr->image, time_color);

                last_image_time = time_color;

                for (unsigned int i = 0;; i++)
                {
                    bool completed = false;
                    completed |= estimator.featureTracker.updateID(i);
                    if (!completed) break;
                }

                if (PUB_THIS_FRAME)
                {
                    pub_count++;

                    std_msgs::msg::Header feature_header = color_msg->header;
                    std::map<int, Eigen::Matrix<double, 7, 1>> image;
                    auto &un_pts       = estimator.featureTracker.cur_un_pts;
                    auto &cur_pts      = estimator.featureTracker.cur_pts;
                    auto &ids          = estimator.featureTracker.ids;
                    auto &pts_velocity = estimator.featureTracker.pts_velocity;

                    for (unsigned int j = 0; j < ids.size(); j++)
                    {
                        if (estimator.featureTracker.track_cnt[j] > 1)
                        {
                            int    p_id       = ids[j];
                            double x          = un_pts[j].x;
                            double y          = un_pts[j].y;
                            double z          = 1;
                            int    v          = p_id * NUM_OF_CAM + 0.5;
                            int    feature_id = v / NUM_OF_CAM;
                            double p_u        = cur_pts[j].x;
                            double p_v        = cur_pts[j].y;
                            double velocity_x = pts_velocity[j].x;
                            double velocity_y = pts_velocity[j].y;

                            assert(z == 1);
                            Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
                            xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
                            image[feature_id] = xyz_uv_velocity;
                        }
                    }

                    if (!init_pub)
                    {
                        init_pub = true;
                    }
                    else
                    {
                        if (!init_feature)
                        {
                            init_feature = true;
                            continue;
                        }
                        if (!image.empty())
                        {
                            m_feature.lock();
                            feature_buf.push(
                                std::make_pair(std::make_pair(feature_header, depth_msg), std::move(image)));
                            m_feature.unlock();
                            con_estimator.notify_one();
                        }
                        else
                        {
                            rate_limiter_.restart(time_color);
                            pub_count = 0;
                            continue;
                        }
                    }

                    if (SHOW_TRACK)
                    {
                        cv::Mat show_img = ptr->image;
                        ptr = cv_bridge::cvtColor(ptr, sensor_msgs::image_encodings::BGR8);
                        cv::Mat stereo_img = ptr->image;
                        cv::Mat tmp_img    = stereo_img.rowRange(0, ROW);
                        cv::cvtColor(show_img, tmp_img, cv::COLOR_GRAY2RGB);

                        for (unsigned int j = 0; j < estimator.featureTracker.cur_pts.size(); j++)
                        {
                            if (estimator.featureTracker.track_cnt[j] > 1)
                            {
                                double len = std::min(
                                    1.0, 1.0 * estimator.featureTracker.track_cnt[j] / WINDOW_SIZE);
                                cv::circle(tmp_img, estimator.featureTracker.cur_pts[j], 5,
                                           cv::Scalar(255 * (1 - len), 0, 255 * len), -1);
                            }
                        }
                        if (USE_IMU)
                        {
                            for (auto &predict_pt : estimator.featureTracker.predict_pts)
                                cv::circle(tmp_img, predict_pt, 2, cv::Scalar(0, 255, 0), -1);
                        }

                        m_vis.lock();
                        vis_img_buf.push(std::make_pair(feature_header, tmp_img));
                        m_vis.unlock();
                    }
                }
                static double whole_process_time = 0;
                static size_t cnt_frame          = 0;
                ++cnt_frame;
                whole_process_time += t_r.toc();
                RCLCPP_DEBUG(get_logger(), "average feature tracking costs: %f", whole_process_time / cnt_frame);
            }
            std::this_thread::sleep_for(dura);
        }
    }

    [[noreturn]] void process()
    {
        while (true)
        {
            std::unique_lock<std::mutex> locker(m_feature);
            while (feature_buf.empty())
                con_estimator.wait(locker);

            const long q_at_pop = static_cast<long>(feature_buf.size());  // [SW1-2155 E-4] 꺼낼 때 줄 길이(이 프레임 포함)
            auto feature_msg = std::move(feature_buf.front());
            feature_buf.pop();
            locker.unlock();

            TicToc t_backend;
            m_backend.lock();
            if (consumeResetRequest())  // [SW1-1883 후속] 스탬프 간극 재시작 — 이 프레임은 버림
            {
                m_backend.unlock();
                continue;
            }
            TicToc t_lag_cap_hold;  // [SW1-2155 E-4] proc_p90 — m_backend 를 쥔 동안(판단·processImage·발행)의 벽시계

            // [SW1-2155 E-4] 밀림 상한 — 꺼낸 프레임이 상한보다 오래됐으면 건너뛰고 줄의 더 새 프레임으로(끄면 셈만).
            //   m_backend 를 쥔 뒤라 solver_flag 가 판단 도중 안 바뀐다(트래커 재시작 길도 m_backend 를 쥐고 바꾼다).
            //   줄 엿보기·꺼내기는 m_feature 를 한 번 쥔 안에서 함께 한다 — 잠금 순서 m_backend → m_feature(consumeResetRequest 와 같음).
            const bool lag_cap_nonlinear = estimator.solver_flag == Estimator::NON_LINEAR;
            setNonlinearMirror(lag_cap_nonlinear);  // 트래커가 잠금 없이 읽는 해 섬 거울
            {
                lag_cap::TakeContext ctx;
                ctx.cap_cfg          = LAG_CAP_S;
                ctx.nonlinear        = lag_cap_nonlinear;
                ctx.resetting        = estimator.reset_request_.load();
                ctx.last_processed_t = lag_cap_last_processed_t_;
                lag_cap_events_.clear();
                lag_cap_decisions_.clear();
                {
                    std::lock_guard<std::mutex> feature_lock(m_feature);
                    lag_cap::takeFreshest(
                        feature_buf, feature_msg, q_at_pop, ctx,
                        [](const auto &m) { return rclcpp::Time(m.first.first.stamp).seconds(); },
                        [this](double header_t) { return estimator.lagPop(header_t); },
                        [this](const lag_cap::FrameInfo &fi)
                        {
                            lag_cap::Monitor::Output out = lag_cap_mon_.onDecision(fi, LAG_CAP_S);
                            if (out.window_done || out.run.started || out.run.ended)
                                lag_cap_events_.push_back(out);
                            if (lag_cap::logsDecision(fi))
                                lag_cap_decisions_.push_back(fi);
                        });
                }
                // 줄 잠금을 놓은 뒤 찍는다(트래커가 줄에 넣는 걸 로그 쓰기 동안 막지 않게). 로거는 한 번만 만든다(E-2 와 같음).
                static const rclcpp::Logger lag_cap_logger = rclcpp::get_logger("vins_lag_cap");
                // 판단 줄(DEBUG, 기본 INFO 에선 안 나오고 글자도 안 만든다) — under_cap 이 아닌 판단만, 판단 순서대로
                for (const lag_cap::FrameInfo &fi : lag_cap_decisions_)
                    RCLCPP_DEBUG(lag_cap_logger, "%s", lag_cap::decisionLine(fi).c_str());
                for (const lag_cap::Monitor::Output &out : lag_cap_events_)
                {
                    if (out.window_done)
                        RCLCPP_INFO(lag_cap_logger, "%s", lag_cap::windowLine(out.window).c_str());
                    if (out.run.ended)
                        RCLCPP_INFO(lag_cap_logger, "%s",
                                    lag_cap::runEndLine(out.run.end_t, out.run.len_s, out.run.count).c_str());
                    if (out.run.started)
                        RCLCPP_INFO(lag_cap_logger, "%s",
                                    lag_cap::runStartLine(out.run.start_t, out.run.start_L, out.run.start_q).c_str());
                }
            }
            const double lag_cap_header_t = rclcpp::Time(feature_msg.first.first.stamp).seconds();
            // 처리 사진 사이 헤더 간격 — NON_LINEAR 일 때만 센다(재시작을 건넌 간격은 E-4 와 무관)
            const double lag_cap_gap_s = lag_cap_nonlinear ? lag_cap_header_t - lag_cap_last_processed_t_
                                                           : std::numeric_limits<double>::quiet_NaN();

            sensor_msgs::msg::PointCloud::ConstSharedPtr relo_msg = nullptr;
            while (!relo_buf.empty())
            {
                relo_msg = relo_buf.front();
                relo_buf.pop();
            }

            if (relo_msg != nullptr)
            {
                std::vector<Eigen::Vector3d> match_points;
                double frame_stamp = rclcpp::Time(relo_msg->header.stamp).seconds();
                for (auto point : relo_msg->points)
                {
                    Eigen::Vector3d u_v_id;
                    u_v_id.x() = point.x;
                    u_v_id.y() = point.y;
                    u_v_id.z() = point.z;
                    match_points.push_back(u_v_id);
                }
                Eigen::Vector3d    relo_t(relo_msg->channels[0].values[0],
                                          relo_msg->channels[0].values[1],
                                          relo_msg->channels[0].values[2]);
                Eigen::Quaterniond relo_q(relo_msg->channels[0].values[3],
                                          relo_msg->channels[0].values[4],
                                          relo_msg->channels[0].values[5],
                                          relo_msg->channels[0].values[6]);
                Eigen::Matrix3d    relo_r = relo_q.toRotationMatrix();
                int frame_index           = relo_msg->channels[0].values[7];
                estimator.setReloFrame(frame_stamp, frame_index, match_points, relo_t, relo_r);
            }

            cv::Mat depth_img;
            if (feature_msg.first.second == nullptr)
            {
                depth_img = cv::Mat(ROW, COL, CV_16UC1, cv::Scalar(0));
            }
            else
            {
                const auto &enc = feature_msg.first.second->encoding;
                if (enc == "mono16" || enc == "16UC1")
                    depth_img = cv_bridge::toCvShare(feature_msg.first.second)->image;
                else if (enc == "32FC1")
                {
                    cv::Mat depth_32fc1 = cv_bridge::toCvShare(feature_msg.first.second)->image;
                    depth_32fc1.convertTo(depth_img, CV_16UC1, 1000);
                }
                else
                {
                    RCLCPP_ERROR(get_logger(), "Unknown depth encoding: %s", enc.c_str());
                    depth_img = cv::Mat(ROW, COL, CV_16UC1, cv::Scalar(0));
                }
            }
            estimator.f_manager.inputDepth(depth_img);

            double feature_time = rclcpp::Time(feature_msg.first.first.stamp).seconds();

            TicToc t_processImage;
            estimator.processImage(feature_msg.second, feature_msg.first.first);
            setNonlinearMirror(estimator.solver_flag == Estimator::NON_LINEAR);
            // [SW1-2155 E-4] 간격 지킴의 '마지막 처리 프레임' — processImage 를 부를 때마다(INITIAL 포함) 갱신
            lag_cap_last_processed_t_ = lag_cap_header_t;

            std_msgs::msg::Header header = feature_msg.first.first;
            header.frame_id              = "map";
            pubOdometry(estimator, header);
            pubTF(estimator, header);
            pubKeyframe(estimator);
            if (relo_msg != nullptr)
                pubRelocalization(estimator);

            // [SW1-2155 P2-1] 평가 기록용 카메라 자세 — show_track 0 이어도 publish_camera_pose 면 이것만 낸다.
            //   잠금 안에서 낸다: 푼 뒤 읽으면 그 사이 영상 재시작(clearState)과 겹칠 수 있다(critic 1차).
            if (!SHOW_TRACK && PUBLISH_CAMERA_POSE)
                pubCameraPose(estimator, header);

            lag_cap_mon_.onProcessed(lag_cap_gap_s, t_lag_cap_hold.toc() / 1000.0);  // toc 는 ms
            m_backend.unlock();

            if (SHOW_TRACK)
            {
                pubKeyPoses(estimator, header);
                pubCameraPose(estimator, header);
                pubPointCloud(estimator, header);
                visualizeFeatureFilter(feature_msg.second, feature_time);
            }

            static int    cnt_frame          = 0;
            static double whole_process_time = 0;
            double        per_process_time   = t_backend.toc();
            cnt_frame++;
            whole_process_time += per_process_time;
            printStatistics(estimator, per_process_time);
            RCLCPP_DEBUG(get_logger(), "average backend costs: %f", whole_process_time / cnt_frame);
            std::this_thread::sleep_for(dura);
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    std::shared_ptr<EstimatorNode> node;
    try {
        node = std::make_shared<EstimatorNode>();
    } catch (const std::exception & e) {
        // [SW1-1948] 설정 파일 경로 오류 같은 기동 실패는 abort(코어 덤프) 대신 사유를 남기고 exit 1 로 끝낸다.
        RCLCPP_FATAL(rclcpp::get_logger("vins_estimator"), "기동 실패: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
