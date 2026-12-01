// [SW1-2155 후속] init 진단 기록 줄 [INIT-DIAG] — 순수 누적기·형식 문자열 + 실물 Estimator 배선 시험
//
// 왜: 워밍업 게이트는 바퀴·다리만 보고 열려, 들고 움직이는 중에도 init 할 수 있다. 실제 로봇에서 얼마나
//   잦은지 재려면 init 순간의 IMU 움직임이 로그 파일에 남아야 한다(기존 printf 는 화면에만 나옴).
//   이 시험은 줄 글자(분석 도구가 정규식으로 읽음)와 값, 세션 경계, '기록만 한다'는 성질을 본다.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

#include "../src/estimator/estimator.h"
#include "../src/utility/init_motion_diag.h"
#include "../src/utility/parameters.h"

namespace imd = init_motion_diag;

// ---- 순수 누적기 ----
TEST(InitMotionDiag, EmptyIsZero)
{
    imd::Accumulator a;
    const imd::MotionStats s = a.sessionStats();
    EXPECT_EQ(s.n, 0);
    EXPECT_DOUBLE_EQ(s.gyro_mean, 0.0);
    EXPECT_DOUBLE_EQ(s.acc_min, 0.0);
    EXPECT_DOUBLE_EQ(s.covered_s, 0.0);
    EXPECT_EQ(a.statsBetween(0.0, 100.0).n, 0);
}

TEST(InitMotionDiag, MeanMaxMinStd)
{
    imd::Accumulator a;
    // |a| = 9, 10, 11 (평균 10, 표준편차 sqrt(2/3)), 자이로 크기 = 0.1, 0.5(3-4-5 → 0.3,0.4), 0.2
    a.add(1.0, Eigen::Vector3d(0, 0, 9), Eigen::Vector3d(0, 0, 0.1), false);
    a.add(1.1, Eigen::Vector3d(0, 6, 8), Eigen::Vector3d(0.3, 0.4, 0), true);
    a.add(1.2, Eigen::Vector3d(0, 0, -11), Eigen::Vector3d(0, -0.2, 0), false);
    const imd::MotionStats s = a.sessionStats();
    EXPECT_EQ(s.n, 3);
    EXPECT_NEAR(s.gyro_mean, (0.1 + 0.5 + 0.2) / 3.0, 1e-12);
    EXPECT_NEAR(s.gyro_max, 0.5, 1e-12);
    EXPECT_NEAR(s.acc_min, 9.0, 1e-12);
    EXPECT_NEAR(s.acc_max, 11.0, 1e-12);
    EXPECT_NEAR(s.acc_std, std::sqrt(2.0 / 3.0), 1e-9);
    EXPECT_EQ(s.wheel_moving, 1);
    EXPECT_NEAR(s.covered_s, 0.2, 1e-12);
    const imd::MotionStats w = a.statsBetween(0.0, 10.0);
    EXPECT_EQ(w.n, 3);
    EXPECT_NEAR(w.acc_std, s.acc_std, 1e-9);
    EXPECT_NEAR(w.gyro_mean, s.gyro_mean, 1e-12);
}

// 시각이 앞 표본보다 늦지 않은 표본은 무시(같은 표본 되풀이 방어)
TEST(InitMotionDiag, IgnoresNonIncreasingTime)
{
    imd::Accumulator a;
    a.add(1.0, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1), false);
    a.add(1.0, Eigen::Vector3d(0, 0, 50), Eigen::Vector3d(0, 0, 9), true);  // 같은 시각
    a.add(0.9, Eigen::Vector3d(0, 0, 50), Eigen::Vector3d(0, 0, 9), true);  // 되돌이
    a.add(1.1, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1), false);
    const imd::MotionStats s = a.sessionStats();
    EXPECT_EQ(s.n, 2);
    EXPECT_NEAR(s.acc_max, 9.8, 1e-12);
    EXPECT_EQ(s.wheel_moving, 0);
    EXPECT_EQ(a.statsBetween(0.0, 2.0).n, 2);
}

// 보관은 최근 5 s — 잘린 앞부분은 창 통계에서 빠지고 '덮음'이 짧아진다. 세션 통계는 잘리지 않는다.
TEST(InitMotionDiag, KeepWindowTrimsAndCovered)
{
    imd::Accumulator a;
    for (int i = 0; i <= 800; ++i)  // 0.0 ~ 8.0 s, 0.01 s 간격
        a.add(0.01 * i, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1), false);
    EXPECT_EQ(a.sessionStats().n, 801);
    EXPECT_NEAR(a.sessionStats().covered_s, 8.0, 1e-9);
    const imd::MotionStats w = a.statsBetween(1.0, 7.0);  // 3.0 s 앞은 이미 잘림
    EXPECT_NEAR(w.covered_s, 4.0, 1e-6);
    EXPECT_EQ(w.n, 401);
    EXPECT_LT(w.covered_s, 7.0 - 1.0);
}

// statsBetween 경계 — 양 끝 포함
TEST(InitMotionDiag, StatsBetweenInclusiveEdges)
{
    imd::Accumulator a;
    for (int i = 0; i < 5; ++i)
        a.add(10.0 + 0.5 * i, Eigen::Vector3d(0, 0, 9.0 + i), Eigen::Vector3d::Zero(), false);  // 10,10.5,...,12
    EXPECT_EQ(a.statsBetween(10.5, 11.5).n, 3);
    EXPECT_NEAR(a.statsBetween(10.5, 11.5).acc_min, 10.0, 1e-12);
    EXPECT_NEAR(a.statsBetween(10.5, 11.5).acc_max, 12.0, 1e-12);
    EXPECT_NEAR(a.statsBetween(10.5, 11.5).covered_s, 1.0, 1e-12);
    EXPECT_EQ(a.statsBetween(10.6, 11.4).n, 1);
    EXPECT_NEAR(a.statsBetween(10.6, 11.4).covered_s, 0.0, 1e-12);
    EXPECT_EQ(a.statsBetween(12.1, 13.0).n, 0);
}

TEST(InitMotionDiag, ResetClearsEverything)
{
    imd::Accumulator a;
    a.add(5.0, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 1.0), true);
    a.reset();
    EXPECT_EQ(a.sessionStats().n, 0);
    EXPECT_EQ(a.statsBetween(0.0, 10.0).n, 0);
    a.add(1.0, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1), false);  // 시각도 새로 시작
    EXPECT_EQ(a.sessionStats().n, 1);
    EXPECT_EQ(a.sessionStats().wheel_moving, 0);
}

// 첫자세 통계 — 벗어남 부호, 창 길이, 자이로
TEST(InitMotionDiag, FirstPoseStats)
{
    std::vector<std::pair<double, std::pair<Eigen::Vector3d, Eigen::Vector3d>>> v;
    v.push_back({100.000, {Eigen::Vector3d(0, 0, 8.2), Eigen::Vector3d(0, 0, 0.2)}});
    v.push_back({100.005, {Eigen::Vector3d(0, 0, 8.2), Eigen::Vector3d(0, 0.6, 0)}});
    imd::FirstPoseStats s = imd::firstPoseStats(v, Eigen::Vector3d(0, 0, 8.2), 9.8);
    EXPECT_EQ(s.n, 2);
    EXPECT_NEAR(s.window_ms, 5.0, 1e-6);
    EXPECT_NEAR(s.acc_norm, 8.2, 1e-12);
    EXPECT_NEAR(s.deviation_pct, (8.2 - 9.8) / 9.8 * 100.0, 1e-9);
    EXPECT_LT(s.deviation_pct, 0.0) << "중력보다 작으면 음수";
    EXPECT_NEAR(s.gyro_mean, 0.4, 1e-12);
    EXPECT_NEAR(s.gyro_max, 0.6, 1e-12);
    EXPECT_NEAR(s.sample_acc_min, 8.2, 1e-12);
    EXPECT_NEAR(s.sample_acc_max, 8.2, 1e-12);
    EXPECT_NEAR(s.sample_acc_std, 0.0, 1e-12);
    s = imd::firstPoseStats(v, Eigen::Vector3d(0, 0, 10.29), 9.8);
    EXPECT_GT(s.deviation_pct, 0.0) << "크면 양수";
    // 표본 0개(평균은 호출측이 정함)
    // 표본|a| 최소·최대·흔들림 — 9, 11 이면 평균 10·표준편차 1
    v.push_back({100.010, {Eigen::Vector3d(0, 0, 9.0), Eigen::Vector3d::Zero()}});
    v.push_back({100.015, {Eigen::Vector3d(0, 11.0, 0), Eigen::Vector3d::Zero()}});
    v.erase(v.begin(), v.begin() + 2);
    s = imd::firstPoseStats(v, Eigen::Vector3d(0, 0, 10.0), 9.8);
    EXPECT_NEAR(s.sample_acc_min, 9.0, 1e-12);
    EXPECT_NEAR(s.sample_acc_max, 11.0, 1e-12);
    EXPECT_NEAR(s.sample_acc_std, 1.0, 1e-12);
    v.clear();
    s = imd::firstPoseStats(v, Eigen::Vector3d(0, 0, 9.8), 9.8);
    EXPECT_EQ(s.n, 0);
    EXPECT_DOUBLE_EQ(s.window_ms, 0.0);
    EXPECT_DOUBLE_EQ(s.gyro_mean, 0.0);
}

// 형식 문자열 — 설계 §2 글자 그대로(분석 도구가 읽음)
TEST(InitMotionDiag, FirstPoseLineFormat)
{
    imd::FirstPoseStats s;
    s.n             = 21;
    s.window_ms     = 100.0;
    s.acc           = Eigen::Vector3d(0.1, -0.2, 8.15);
    s.acc_norm      = 8.153;
    s.deviation_pct  = -16.89;
    s.sample_acc_min = 7.5;
    s.sample_acc_max = 8.9;
    s.sample_acc_std = 0.31;
    s.gyro_mean      = 0.365;
    s.gyro_max       = 0.9;
    EXPECT_EQ(imd::firstPoseLine(2, 211.25, s),
              "[INIT-DIAG] 첫자세 세션#2 t=211.250 n=21 창=100.0ms acc=(0.100, -0.200, 8.150) |a|=8.153 "
              "벗어남=-16.89% 표본|a| 7.500~8.900 흔들림=0.310 자이로 평균=0.365 최대=0.900 rad/s");
}

TEST(InitMotionDiag, InitEndLineFormat)
{
    imd::MotionStats w, s;
    w.n = 100; w.gyro_mean = 0.5; w.gyro_max = 0.75; w.acc_min = 9.6; w.acc_max = 10.0;
    w.acc_std = 0.2; w.wheel_moving = 3; w.covered_s = 0.99;
    s.n = 350; s.gyro_mean = 0.143; s.gyro_max = 0.75; s.acc_min = 9.5; s.acc_max = 10.1;
    s.wheel_moving = 7;
    EXPECT_EQ(imd::initEndLine(3, 101.01, "static", "READY", 8, 3, 8, 2.0, 0.005, 0.5, 100.01, 1.0, w, s),
              "[INIT-DIAG] init끝 세션#3 t=101.010 경로=static 게이트=READY(정지실증 8/표본 3/총 8) "
              "기다림=2.00s |Bg|=0.0050 |Ba|=0.500 | 창 t0=100.010 1.00s(덮음 0.99s) n=100: 자이로 평균=0.500 "
              "최대=0.750 rad/s, |a| 9.600~10.000 흔들림=0.200, 바퀴움직임 3 | 세션 n=350: 자이로 평균=0.143 "
              "최대=0.750 rad/s, |a| 9.500~10.100, 바퀴움직임 7");
}

TEST(InitMotionDiag, WrapDeg)
{
    EXPECT_DOUBLE_EQ(imd::wrapDeg(0.0), 0.0);
    EXPECT_DOUBLE_EQ(imd::wrapDeg(180.0), 180.0);
    EXPECT_DOUBLE_EQ(imd::wrapDeg(-180.0), 180.0);
    EXPECT_NEAR(imd::wrapDeg(190.0), -170.0, 1e-12);
    EXPECT_NEAR(imd::wrapDeg(-190.0), 170.0, 1e-12);
    EXPECT_NEAR(imd::wrapDeg(-340.0), 20.0, 1e-12);
    EXPECT_NEAR(imd::wrapDeg(725.0), 5.0, 1e-12);
}

// 세션끝 줄 세 갈래 — 정상(세션yaw 는 감쌈, 누적기는 안 감쌈, 차는 감쌈)·init 안 끝남·정화pose 없음
TEST(InitMotionDiag, SessionEndLineFormat)
{
    constexpr double kD2R = M_PI / 180.0;
    imd::SessionEndInput in;
    in.session      = 2;
    in.t            = 13.0;
    in.age_s        = 3.0;
    in.init_done    = true;
    in.has_clean    = true;
    in.clean_t      = 12.0;
    in.init_end_yaw = 170.0 * kD2R;
    in.clean_yaw    = -170.0 * kD2R;  // 세션yaw = −340 → +20 으로 감쌈
    in.init_end_acc = 0.1;
    in.clean_acc    = 0.1 + 15.0 * kD2R;
    in.bg           = 0.004;
    in.ba           = 0.5;
    EXPECT_EQ(imd::sessionEndLine(in),
              "[INIT-DIAG] 세션끝 세션#2 t=13.000 나이=3.00s 정화t=12.000 | init끝→정화: 세션yaw +20.00 deg, "
              "누적기 +15.00 deg, 차 +5.00 deg | |Bg|=0.0040 |Ba|=0.500");
    in.clean_acc = 0.1 + 400.0 * kD2R;  // 누적기는 한 바퀴 넘어도 그대로, 차는 감쌈(20 − 400 = −380 → −20)
    const std::string l = imd::sessionEndLine(in);
    EXPECT_NE(l.find("누적기 +400.00 deg, 차 -20.00 deg"), std::string::npos) << l;

    in.has_clean = false;
    EXPECT_EQ(imd::sessionEndLine(in), "[INIT-DIAG] 세션끝 세션#2 t=13.000 나이=3.00s 정화pose 없음");
    in.init_done = false;
    EXPECT_EQ(imd::sessionEndLine(in), "[INIT-DIAG] 세션끝 세션#2 t=13.000 나이=3.00s init 안 끝남");
}

// ---- 실물 Estimator 배선 ----
namespace
{

std::mutex               g_log_mutex;
std::vector<std::string> g_logs;

void CaptureLog(const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
                const char *format, va_list *args)
{
    char    buf[4096];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_logs.emplace_back(buf);
}

int CountLogs(const std::string &needle)
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    int n = 0;
    for (const auto &l : g_logs)
        if (l.find(needle) != std::string::npos)
            ++n;
    return n;
}

std::string LastLog(const std::string &needle)
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    for (auto it = g_logs.rbegin(); it != g_logs.rend(); ++it)
        if (it->find(needle) != std::string::npos)
            return *it;
    return "";
}

std_msgs::msg::Header HeaderAt(double t)
{
    std_msgs::msg::Header h;
    h.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    return h;
}

// 특징 2개짜리 프레임(깊이 영상은 0 → 깊이 문턱으로 지워지지 않음)
map<int, Eigen::Matrix<double, 7, 1>> TwoFeatures()
{
    map<int, Eigen::Matrix<double, 7, 1>> image;
    Eigen::Matrix<double, 7, 1>           p;
    p << 0.1, 0.2, 1.0, 3.0, 4.0, 0.0, 0.0;
    image[1] = p;
    p << -0.1, 0.1, 1.0, 5.0, 6.0, 0.0, 0.0;
    image[2] = p;
    return image;
}

std::string Fmt(const char *fmt, double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), fmt, v);
    return buf;
}

class InitDiagWiring : public ::testing::Test
{
protected:
    static constexpr double kTd = 0.01;

    void SetUp() override
    {
        saved_ = {STALE_FRAME_DROP, USE_IMU, USE_WHEEL, STATIC_INIT, ESTIMATE_EXTRINSIC,
                  WARMUP_GATE_STILL_SAMPLES};
        USE_IMU                   = 1;
        USE_WHEEL                 = 0;
        STATIC_INIT               = 0;  // INITIAL 단계에서 frame_count++ 만 하는 가장 짧은 길
        ESTIMATE_EXTRINSIC        = 0;
        STALE_FRAME_DROP          = 1;
        WARMUP_GATE_STILL_SAMPLES = 0;
        rcutils_logging_set_output_handler(CaptureLog);
        std::lock_guard<std::mutex> lock(g_log_mutex);
        g_logs.clear();
    }
    void TearDown() override
    {
        STALE_FRAME_DROP          = saved_[0];
        USE_IMU                   = saved_[1];
        USE_WHEEL                 = saved_[2];
        STATIC_INIT               = saved_[3];
        ESTIMATE_EXTRINSIC        = saved_[4];
        WARMUP_GATE_STILL_SAMPLES = saved_[5];
    }

    static void Prepare(Estimator &est)
    {
        est.td = kTd;
        est.f_manager.inputDepth(cv::Mat(16, 16, CV_16UC1, cv::Scalar(0)));
    }
    // t0 부터 0.005 s 간격으로 n 개
    static void FeedImu(Estimator &est, double t0, int n, const Eigen::Vector3d &acc,
                        const Eigen::Vector3d &gyr)
    {
        for (int i = 0; i < n; ++i)
            est.inputIMU(t0 + 0.005 * i, acc, gyr);
    }

    std::vector<int> saved_;
};

}  // namespace

// 첫자세 줄은 세션마다 1줄 — n·|a|·벗어남·자이로가 넣은 표본과 같고, clearState 뒤 세션#2, 통계는 비워진다
TEST_F(InitDiagWiring, FirstPoseLinePerSessionAndClearState)
{
    const Eigen::Vector3d acc(0.0, 0.5, 9.7);
    const Eigen::Vector3d gyr(0.0, 0.0, 0.3);
    Estimator             est;
    Prepare(est);
    FeedImu(est, 100.0, 101, acc, gyr);  // 100.000 ~ 100.500

    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(100.2));
    ASSERT_EQ(est.frame_count, 1);
    EXPECT_EQ(CountLogs("[INIT-DIAG] 첫자세"), 1);
    std::string line = LastLog("[INIT-DIAG] 첫자세");
    const int   n1   = est.init_motion_diag_.sessionStats().n;  // 첫 프레임 표본은 모두 새것 → 첫자세 n 과 같다
    ASSERT_GT(n1, 0);
    EXPECT_NE(line.find("[INIT-DIAG] 첫자세 세션#1 t=100.210 n=" + std::to_string(n1) + " "),
              std::string::npos)
        << line;
    EXPECT_NE(line.find(Fmt("|a|=%.3f ", acc.norm())), std::string::npos) << line;
    EXPECT_NE(line.find(Fmt("벗어남=%.2f%%", (acc.norm() - G.norm()) / G.norm() * 100.0)),
              std::string::npos)
        << line;
    EXPECT_NE(line.find("acc=(0.000, 0.500, 9.700)"), std::string::npos) << line;
    EXPECT_NE(line.find(Fmt("표본|a| %.3f~", acc.norm()) + Fmt("%.3f 흔들림=0.000 ", acc.norm())),
              std::string::npos)
        << line;
    EXPECT_NE(line.find("자이로 평균=0.300 최대=0.300 rad/s"), std::string::npos) << line;
    EXPECT_NEAR(est.init_diag_first_t_, 100.2 + kTd, 1e-6);

    // 같은 세션의 다음 프레임 — 첫자세 줄은 더 없고, 표본은 계속 쌓인다(INITIAL)
    img = TwoFeatures();
    est.processImage(img, HeaderAt(100.3));
    EXPECT_EQ(CountLogs("[INIT-DIAG] 첫자세"), 1);
    EXPECT_GT(est.init_motion_diag_.sessionStats().n, n1);

    // 재시작 — 통계·첫자세 시각은 비우고 세션 번호는 이어 센다
    est.clearState();
    EXPECT_EQ(est.init_motion_diag_.sessionStats().n, 0);
    EXPECT_EQ(est.init_motion_diag_.statsBetween(0.0, 1e12).n, 0);
    EXPECT_DOUBLE_EQ(est.init_diag_first_t_, -1.0);
    EXPECT_EQ(est.init_diag_session_, 1);
    est.td = kTd;
    FeedImu(est, 101.0, 101, acc, gyr);
    img = TwoFeatures();
    est.processImage(img, HeaderAt(101.2));
    EXPECT_EQ(CountLogs("[INIT-DIAG] 첫자세"), 2);
    line = LastLog("[INIT-DIAG] 첫자세");
    EXPECT_NE(line.find("세션#2 t=101.210 "), std::string::npos) << line;
    EXPECT_EQ(CountLogs("[INIT-DIAG] init끝"), 0) << "init 이 끝나지 않았다";
}

// 표본은 INITIAL 동안만 모은다
TEST_F(InitDiagWiring, FeedsOnlyWhileInitial)
{
    Estimator est;
    est.feedInitDiag(200.0, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1));
    EXPECT_EQ(est.init_motion_diag_.sessionStats().n, 1);
    est.solver_flag = Estimator::NON_LINEAR;
    est.feedInitDiag(200.1, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1));
    EXPECT_EQ(est.init_motion_diag_.sessionStats().n, 1) << "init 뒤에는 쌓지 않는다";
    est.solver_flag = Estimator::INITIAL;
    est.feedInitDiag(200.2, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.1));
    EXPECT_EQ(est.init_motion_diag_.sessionStats().n, 2);
}

// init끝 줄 — 창(Headers[0]~Headers[frame_count], td 더함)과 세션 통계가 넣은 표본대로, 게이트 OFF
TEST_F(InitDiagWiring, InitEndLineValuesGateOff)
{
    Estimator est;
    est.td                       = kTd;
    est.init_diag_session_       = 3;
    est.init_diag_first_t_       = 99.01;
    est.frame_count              = WINDOW_SIZE;
    est.Headers[0]               = 100.0;
    est.Headers[WINDOW_SIZE]     = 101.0;
    est.Bgs[WINDOW_SIZE]         = Eigen::Vector3d(0.003, 0.0, 0.004);
    est.Bas[WINDOW_SIZE]         = Eigen::Vector3d(0.3, 0.4, 0.0);
    // 98.005 ~ 101.495, 0.01 간격 350개. 창 [100.01, 101.01] 안(i=201..300, 100개)만 0.5 rad/s·|a| 9.6/10.0 번갈아,
    //   그 가운데 10개는 바퀴가 움직임.
    for (int i = 0; i < 350; ++i)
    {
        const double t   = 98.005 + 0.01 * i;
        const bool   in  = (i >= 201 && i <= 300);
        const double a   = in ? ((i % 2) ? 9.6 : 10.0) : 9.8;
        const double w   = in ? 0.5 : 0.0;
        est.last_wheel_speed_.store((in && i < 211) ? 1.0 : 0.0);
        est.feedInitDiag(t, Eigen::Vector3d(0, 0, a), Eigen::Vector3d(0, 0, w));
    }
    est.logInitEndDiag("static");
    EXPECT_EQ(CountLogs("[INIT-DIAG] init끝"), 1);
    EXPECT_EQ(LastLog("[INIT-DIAG] init끝"),
              "[INIT-DIAG] init끝 세션#3 t=101.010 경로=static 게이트=OFF(정지실증 0/표본 0/총 0) "
              "기다림=2.00s |Bg|=0.0050 |Ba|=0.500 | 창 t0=100.010 1.00s(덮음 0.99s) n=100: 자이로 평균=0.500 "
              "최대=0.500 rad/s, |a| 9.600~10.000 흔들림=0.200, 바퀴움직임 10 | 세션 n=350: 자이로 평균=0.143 "
              "최대=0.500 rad/s, |a| 9.600~10.000, 바퀴움직임 10");
    // 세션끝 줄의 기준점이 잡혔다
    EXPECT_TRUE(est.init_diag_end_valid_);
    EXPECT_DOUBLE_EQ(est.init_diag_end_acc_, est.seedBridgeYawNow());
    est.clearState();
    EXPECT_FALSE(est.init_diag_end_valid_) << "새 세션은 init 전";
}

// 세션끝 줄은 captureRebootSeed 맨 앞에서 한 줄 — 세 갈래, 그리고 캡처 결과(재료·seed_cap_*)는 그대로
TEST_F(InitDiagWiring, SessionEndLineAtCaptureAndCaptureUnchanged)
{
    constexpr double kD2R = M_PI / 180.0;
    {
        // init 안 끝남 — 재료도 없어 원점 폴백
        Estimator est;
        est.init_diag_session_ = 2;
        est.init_diag_first_t_ = 10.0;
        est.captureRebootSeed(13.5);
        EXPECT_EQ(LastLog("[INIT-DIAG] 세션끝"),
                  "[INIT-DIAG] 세션끝 세션#2 t=13.500 나이=3.50s init 안 끝남");
        EXPECT_FALSE(est.seed_pending_);
    }
    {
        // init 은 끝났는데 정화pose 없음
        Estimator est;
        est.init_diag_session_   = 2;
        est.init_diag_first_t_   = 10.0;
        est.init_diag_end_valid_ = true;
        est.captureRebootSeed(13.5);
        EXPECT_EQ(LastLog("[INIT-DIAG] 세션끝"),
                  "[INIT-DIAG] 세션끝 세션#2 t=13.500 나이=3.50s 정화pose 없음");
    }
    {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        g_logs.clear();
    }
    // 정상 — 정화pose 가 재료로 쓰이고, 세션끝 줄은 캡처 줄보다 먼저
    Estimator est;
    est.init_diag_session_   = 2;
    est.init_diag_first_t_   = 10.0;
    est.init_diag_end_valid_ = true;
    est.init_diag_end_yaw_   = 170.0 * kD2R;
    est.init_diag_end_acc_   = 0.1;
    est.clean_pose_t_        = 12.0;
    est.clean_P_             = Eigen::Vector3d(1.0, 2.0, 0.1);
    est.clean_yaw_           = -170.0 * kD2R;
    est.clean_bridge_        = reboot_seed::BridgeSnap{12.0, 0.1 + 15.0 * kD2R, 1.0, 2.0, 0.0};
    est.Bgs[est.frame_count] = Eigen::Vector3d(0.0, 0.0, 0.004);
    est.Bas[est.frame_count] = Eigen::Vector3d(0.0, 0.3, 0.4);
    est.captureRebootSeed(13.0);
    EXPECT_EQ(LastLog("[INIT-DIAG] 세션끝"),
              "[INIT-DIAG] 세션끝 세션#2 t=13.000 나이=3.00s 정화t=12.000 | init끝→정화: 세션yaw +20.00 deg, "
              "누적기 +15.00 deg, 차 +5.00 deg | |Bg|=0.0040 |Ba|=0.500");
    {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        ASSERT_EQ(g_logs.size(), 4u) << "세션끝 + 캡처·DIAG·BRIDGE";
        EXPECT_EQ(g_logs[0].rfind("[INIT-DIAG] 세션끝", 0), 0u);
        EXPECT_EQ(g_logs[1].rfind("[REBOOT-SEED] t=13.000 시드 캡처(정화pose)", 0), 0u) << g_logs[1];
    }
    // 캡처 결과는 세션끝 줄과 무관하게 지금 규칙 그대로(seed 비활성이라 재료 값 그대로)
    EXPECT_TRUE(est.seed_pending_);
    EXPECT_TRUE(est.seed_cap_P_.isApprox(est.clean_P_));
    EXPECT_DOUBLE_EQ(est.seed_cap_yaw_, -170.0 * kD2R);
    EXPECT_DOUBLE_EQ(est.seed_cap_gyro_yaw_, 0.1 + 15.0 * kD2R);
    EXPECT_DOUBLE_EQ(est.seed_cap_bridge_t_, 12.0);
    EXPECT_TRUE(est.init_diag_end_valid_) << "세션끝 줄은 상태를 바꾸지 않는다";
}

// 게이트 상태 이름 — READY·FALLBACK·WAIT(depth 길은 게이트를 거치지 않음), 첫자세 모르면 기다림 −1
TEST_F(InitDiagWiring, InitEndGateNames)
{
    WARMUP_GATE_STILL_SAMPLES = 5;
    {
        Estimator est;
        est.warmup_gate_.setParams({5, 3, 0, 0});
        for (int i = 0; i < 8; ++i)
            est.warmup_gate_.onSample(true, true);
        est.logInitEndDiag("static");
        const std::string l = LastLog("[INIT-DIAG] init끝");
        EXPECT_NE(l.find("게이트=READY(정지실증 8/표본 3/총 8) 기다림=-1.00s"), std::string::npos) << l;
        EXPECT_NE(l.find("세션#0 "), std::string::npos) << l;
    }
    {
        Estimator est;
        est.warmup_gate_.setParams({5, 3, 0, 4});
        for (int i = 0; i < 4; ++i)
            est.warmup_gate_.onSample(false, true);
        est.logInitEndDiag("static");
        const std::string l = LastLog("[INIT-DIAG] init끝");
        EXPECT_NE(l.find("게이트=FALLBACK(정지실증 0/표본 0/총 4)"), std::string::npos) << l;
    }
    {
        Estimator est;
        est.warmup_gate_.setParams({5, 3, 0, 0});
        est.warmup_gate_.onSample(true, true);
        est.logInitEndDiag("depth");
        const std::string l = LastLog("[INIT-DIAG] init끝");
        EXPECT_NE(l.find("경로=depth 게이트=WAIT(정지실증 1/표본 0/총 1)"), std::string::npos) << l;
    }
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    // 출력 처리기를 바꾸기 전에 로깅을 먼저 초기화한다 — 첫 RCLCPP 매크로의 자동 초기화가 처리기를 되돌리지 않게
    if (rcutils_logging_initialize() != RCUTILS_RET_OK)
        return 1;
    return RUN_ALL_TESTS();
}
