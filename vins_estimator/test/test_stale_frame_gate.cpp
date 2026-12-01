// [SW1-2155 E-1·E-6] 재시작 뒤 묵은 프레임 버리기 + 재부팅 원인 문구 회귀 테스트
//
// 결함: 재시작은 IMU 버퍼를 비우지만 뒷단이 밀려 쌓인 프레임은 남는다. 그 프레임들은 남은 IMU 첫
//   표본보다 오래돼, 프레임마다 다음 표본 하나를 거짓 dt 로 되풀이 적분했다(11-30 #3: 22 km 발산).
// 수정: 새 세션의 첫 처리 전에만, IMU 첫 표본보다 이른 프레임을 processImage 맨 앞에서 버린다.
//   순수 판정(stale_frame_gate.h)과 실물 Estimator 배선(흔적 없이 버리는지, 스위치 0 이면 옛 동작)을 본다.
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
#include "../src/estimator/stale_frame_gate.h"
#include "../src/utility/fail_cause.h"
#include "../src/utility/parameters.h"

using stale_frame_gate::Decision;
using stale_frame_gate::decide;
using stale_frame_gate::DropTally;

// ---- 순수 판정 ----
TEST(StaleFrameGate, DecideTable)
{
    // 기동 직후: IMU 가 아직 없음 → 기다림
    EXPECT_EQ(decide(true, false, true, 100.0, 0.0), Decision::kWaitImu);
    // 재시작 뒤 묵은 프레임(IMU 첫 표본보다 이름) → 버림
    EXPECT_EQ(decide(true, false, false, 99.5, 100.0), Decision::kDrop);
    // 첫 새 프레임 → 처리
    EXPECT_EQ(decide(true, false, false, 100.2, 100.0), Decision::kProcess);
    // 첫 처리 뒤에는 간극이 커도(IMU 비어 있어도) 절대 버리지 않는다
    EXPECT_EQ(decide(true, true, false, 90.0, 100.0), Decision::kProcess);
    EXPECT_EQ(decide(true, true, true, 90.0, 100.0), Decision::kProcess);
    // 스위치 끔(또는 USE_IMU 0) → 옛 동작
    EXPECT_EQ(decide(false, false, false, 99.5, 100.0), Decision::kProcess);
    EXPECT_EQ(decide(false, false, true, 99.5, 0.0), Decision::kProcess);
    // 경계: 같은 시각은 처리
    EXPECT_EQ(decide(true, false, false, 100.0, 100.0), Decision::kProcess);
}

TEST(StaleFrameGate, DropTallyEmptyPrintsNothing)
{
    DropTally t;
    EXPECT_FALSE(t.hasDrops());
    EXPECT_EQ(t.count(), 0);
}

TEST(StaleFrameGate, DropTallyAccumulatesAndTracksWorstLag)
{
    DropTally t;
    t.add(99.5, 100.0, 5.0);   // 0.5 s 앞, 벽시계 5.0 s 에 첫 버림
    t.add(99.6, 100.0, 5.1);   // 0.4 s 앞
    // 버리는 도중 재시작이 또 와서 IMU 맨 앞이 바뀌어도 이어 센다
    t.add(100.8, 101.0, 5.2);  // 0.2 s 앞
    t.add(99.0, 101.0, 5.3);   // 2.0 s 앞(가장 묵음)
    EXPECT_TRUE(t.hasDrops());
    EXPECT_EQ(t.count(), 4);
    EXPECT_DOUBLE_EQ(t.firstFrameT(), 99.5);
    EXPECT_DOUBLE_EQ(t.lastFrameT(), 99.0);
    EXPECT_DOUBLE_EQ(t.maxLagS(), 2.0);
    EXPECT_DOUBLE_EQ(t.drainWallS(5.75), 0.75) << "버리는 데 걸린 시간 = 지금 − 첫 버림 벽시계";

    t.reset();
    EXPECT_FALSE(t.hasDrops());
    EXPECT_EQ(t.count(), 0);
    EXPECT_DOUBLE_EQ(t.maxLagS(), 0.0);
    EXPECT_DOUBLE_EQ(t.drainWallS(100.0), 0.0) << "0장이면 0";
    t.add(10.0, 10.25, 50.0);
    EXPECT_DOUBLE_EQ(t.firstFrameT(), 10.0) << "reset 뒤 첫 시각은 새로 잡힌다";
    EXPECT_DOUBLE_EQ(t.maxLagS(), 0.25);
    EXPECT_DOUBLE_EQ(t.drainWallS(50.5), 0.5) << "reset 뒤 첫 벽시계도 새로 잡힌다";
}

// ---- 재부팅 원인 문구 ----
TEST(FailCause, CauseText)
{
    using fail_cause::GuardKind;
    using fail_cause::guardEscalationCause;
    EXPECT_EQ(guardEscalationCause(GuardKind::kStillDrift, 3), "STILL-DRIFT 정지 확정 연속 3회");
    const std::string nonrigid = guardEscalationCause(GuardKind::kGaugeNonrigid, 5);
    EXPECT_NE(nonrigid.find("GAUGE-GUARD"), std::string::npos);
    EXPECT_NE(nonrigid.find("5회"), std::string::npos);
    EXPECT_NE(nonrigid.find("비강체"), std::string::npos);
    const std::string persist = guardEscalationCause(GuardKind::kGaugePersist, 6);
    EXPECT_NE(persist.find("6회"), std::string::npos);
    EXPECT_NE(persist.find("오염 지속"), std::string::npos);
}

TEST(FailCause, LineKeepsSearchedWordsAndAvoidsCountedOnes)
{
    using fail_cause::guardEscalationLine;
    const std::string line = guardEscalationLine("STILL-DRIFT 정지 확정 연속 3회");
    EXPECT_EQ(line, "guard escalation — 원인: STILL-DRIFT 정지 확정 연속 3회");
    EXPECT_EQ(guardEscalationLine(""), "guard escalation — 원인: 알 수 없음");
    // 분석 도구가 세는 글자는 넣지 않는다(재부팅 수·가드 발동 수가 부풀지 않게)
    for (const std::string &l :
         {line, guardEscalationLine(fail_cause::guardEscalationCause(
                    fail_cause::GuardKind::kGaugePersist, 5))})
    {
        EXPECT_EQ(l.find("FAILURE"), std::string::npos) << l;
        EXPECT_EQ(l.find("failure detection"), std::string::npos) << l;
        EXPECT_EQ(l.find("[STILL-DRIFT]"), std::string::npos) << l;
        EXPECT_EQ(l.find("[GAUGE-GUARD]"), std::string::npos) << l;
    }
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

class StaleFrameWiring : public ::testing::Test
{
protected:
    static constexpr double kTd = 0.01;  // 헤더 + td 가 판정 시각인지 보려고 0 이 아닌 값

    void SetUp() override
    {
        saved_ = {STALE_FRAME_DROP, USE_IMU, USE_WHEEL, STATIC_INIT, ESTIMATE_EXTRINSIC};
        USE_IMU            = 1;
        USE_WHEEL          = 0;
        STATIC_INIT        = 0;  // INITIAL 단계에서 frame_count++ 만 하는 가장 짧은 길
        ESTIMATE_EXTRINSIC = 0;
        STALE_FRAME_DROP   = 1;
        rcutils_logging_set_output_handler(CaptureLog);
        std::lock_guard<std::mutex> lock(g_log_mutex);
        g_logs.clear();
    }
    void TearDown() override
    {
        STALE_FRAME_DROP   = saved_[0];
        USE_IMU            = saved_[1];
        USE_WHEEL          = saved_[2];
        STATIC_INIT        = saved_[3];
        ESTIMATE_EXTRINSIC = saved_[4];
    }

    static void Prepare(Estimator &est)
    {
        est.td = kTd;
        est.f_manager.inputDepth(cv::Mat(16, 16, CV_16UC1, cv::Scalar(0)));
    }
    // t0 부터 0.005 s 간격으로 n 개
    static void FeedImu(Estimator &est, double t0, int n)
    {
        const Vector3d acc(0.0, 0.0, 9.8);
        const Vector3d gyr(0.0, 0.0, 0.01);
        for (int i = 0; i < n; ++i)
            est.inputIMU(t0 + 0.005 * i, acc, gyr);
    }
    static size_t ImuSize(Estimator &est)
    {
        std::lock_guard<std::mutex> lock(est.m_imu);
        return est.imu_buf.size();
    }
    static double ImuFront(Estimator &est)
    {
        std::lock_guard<std::mutex> lock(est.m_imu);
        return est.imu_buf.front().first;
    }

    std::vector<int> saved_;
};

}  // namespace

// 묵은 프레임은 흔적 없이 버리고, 버리는 도중 재시작이 와도 이어 센 뒤 첫 새 프레임에서 요약 한 줄
TEST_F(StaleFrameWiring, StaleFramesDroppedWithoutTraceThenFirstFreshProcessed)
{
    Estimator est;
    Prepare(est);
    FeedImu(est, 100.0, 101);  // 100.000 ~ 100.500
    const double headers0 = est.Headers[0];

    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(99.5));  // 판정 시각 99.51 < 100.0 → 버림
    img = TwoFeatures();
    est.processImage(img, HeaderAt(99.6));

    EXPECT_EQ(est.frame_count, 0);
    EXPECT_DOUBLE_EQ(est.Headers[0], headers0);
    EXPECT_EQ(est.f_manager.feature.size(), 0u) << "특징이 들어가면 안 된다";
    EXPECT_TRUE(est.all_image_frame.empty());
    EXPECT_EQ(ImuSize(est), 101u) << "IMU 표본을 꺼내면 안 된다";
    EXPECT_DOUBLE_EQ(ImuFront(est), 100.0);
    EXPECT_DOUBLE_EQ(est.prevTime, -1.0);
    EXPECT_DOUBLE_EQ(est.prevTime_wheel, -1.0);
    EXPECT_DOUBLE_EQ(est.seed_origin_t_, -1.0);
    EXPECT_FALSE(est.initFirstPoseFlag);
    EXPECT_EQ(est.stale_drop_tally_.count(), 2);
    EXPECT_NEAR(est.stale_drop_tally_.maxLagS(), 100.0 - (99.5 + kTd), 1e-6);
    // 던짐(THROTTLE) 기억은 함수 안 static 이라 프로세스 전체가 공유 — 반복·순서에 따라 0장일 수 있다
    EXPECT_LE(CountLogs("[STALE-DROP] 버리는 중"), 1) << "버리는 중 경고는 2 s 에 한 번";
    EXPECT_EQ(CountLogs("[STALE-DROP] 재시작 뒤"), 0) << "아직 요약을 찍으면 안 된다";

    // 버리는 도중 재시작(clearState)이 또 와도 세기는 이어진다
    est.clearState();
    est.td = kTd;
    FeedImu(est, 101.0, 101);  // 101.000 ~ 101.500
    img = TwoFeatures();
    est.processImage(img, HeaderAt(100.8));
    EXPECT_EQ(est.stale_drop_tally_.count(), 3);
    EXPECT_EQ(est.frame_count, 0);

    // 첫 새 프레임 → 평소처럼 처리, 원점 시각 = 헤더 + td
    const double t_fresh = 101.2;
    img = TwoFeatures();
    est.processImage(img, HeaderAt(t_fresh));
    EXPECT_EQ(est.frame_count, 1);
    EXPECT_NEAR(est.Headers[0], t_fresh, 1e-6);
    EXPECT_EQ(est.f_manager.feature.size(), 2u);
    EXPECT_EQ(est.all_image_frame.size(), 1u);
    EXPECT_TRUE(est.initFirstPoseFlag);
    EXPECT_NEAR(est.seed_origin_t_, t_fresh + kTd, 1e-6);
    EXPECT_NEAR(est.prevTime, t_fresh + kTd, 1e-6);
    EXPECT_FALSE(est.stale_drop_tally_.hasDrops()) << "요약 뒤 세기를 비운다";
    EXPECT_EQ(CountLogs("[STALE-DROP] 재시작 뒤"), 1);
    const std::string summary = LastLog("[STALE-DROP] 재시작 뒤");
    EXPECT_NE(summary.find("3장"), std::string::npos) << summary;
    EXPECT_NE(summary.find("프레임 시각"), std::string::npos) << summary;
    EXPECT_NE(summary.find("(버리는 데 "), std::string::npos) << summary;

    // 첫 처리 뒤에는 판정 블록을 거치지 않는다(평소 동작 그대로, 로그도 더 없음)
    const int n_before = CountLogs("[STALE-DROP]");
    img = TwoFeatures();
    est.processImage(img, HeaderAt(101.3));
    EXPECT_EQ(est.frame_count, 2);
    EXPECT_EQ(CountLogs("[STALE-DROP]"), n_before) << "첫 처리 뒤 STALE-DROP 로그 없음";
}

// 버린 프레임이 없으면 요약을 찍지 않는다
TEST_F(StaleFrameWiring, NoSummaryWhenNothingDropped)
{
    Estimator est;
    Prepare(est);
    FeedImu(est, 100.0, 101);
    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(100.1));
    EXPECT_EQ(est.frame_count, 1);
    EXPECT_EQ(CountLogs("[STALE-DROP]"), 0);
}

// 스위치 0 = 옛 동작: 묵은 프레임도 처리하고 원점 시각이 묵은 프레임 시각이 된다
TEST_F(StaleFrameWiring, SwitchOffKeepsOldBehavior)
{
    STALE_FRAME_DROP = 0;
    Estimator est;
    Prepare(est);
    FeedImu(est, 100.0, 101);
    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(99.5));
    EXPECT_EQ(est.frame_count, 1);
    EXPECT_EQ(est.all_image_frame.size(), 1u);
    EXPECT_NEAR(est.seed_origin_t_, 99.5 + kTd, 1e-6);
    EXPECT_EQ(est.stale_drop_tally_.count(), 0);
    EXPECT_EQ(CountLogs("[STALE-DROP]"), 0);
}

// IMU 를 쓰지 않는 설정에서는 판정하지 않는다 — 바깥 조건에서 USE_IMU 가 빠지면 kWaitImu 에서
//   영원히 멈추는 회귀(IMU 버퍼가 늘 비어 있음)를 잡는다. 막히면 ctest 시간 초과로 드러난다.
TEST_F(StaleFrameWiring, ImuOffNeverWaits)
{
    USE_IMU = 0;
    Estimator est;
    Prepare(est);
    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(100.0));
    EXPECT_EQ(est.frame_count, 1);
    EXPECT_EQ(est.stale_drop_tally_.count(), 0);
    EXPECT_EQ(CountLogs("[STALE-DROP]"), 0);
}

// IMU 를 기다리는 동안 재시작 요청이 오면 기존 IMU 대기처럼 이 프레임을 버리고 반환한다
TEST_F(StaleFrameWiring, WaitForImuExitsOnResetRequest)
{
    Estimator est;
    Prepare(est);
    est.reset_request_.store(true);
    auto img = TwoFeatures();
    est.processImage(img, HeaderAt(100.0));  // IMU 없음 → 기다림 → 재시작 요청으로 탈출
    EXPECT_EQ(est.frame_count, 0);
    EXPECT_TRUE(est.all_image_frame.empty());
    EXPECT_EQ(est.f_manager.feature.size(), 0u);
    EXPECT_EQ(est.stale_drop_tally_.count(), 0) << "기다림은 버림으로 세지 않는다";
}

// E-6: 가드 갈래 재부팅 줄에 원인이 붙고, clearState 가 원인을 지운다
TEST_F(StaleFrameWiring, GuardEscalationLogsCauseAndClearStateClearsIt)
{
    Estimator est;
    est.guard_escalation_fire_  = true;
    est.guard_escalation_cause_ =
        fail_cause::guardEscalationCause(fail_cause::GuardKind::kStillDrift, 3);
    est.td                      = 0.01;
    est.Headers[est.frame_count] = 123.0;  // t= 는 이 프레임 시각(헤더 + td)
    EXPECT_TRUE(est.failureDetection());
    EXPECT_EQ(LastLog("[FAIL-CAUSE]"),
              "[FAIL-CAUSE] t=123.010 guard escalation — 원인: STILL-DRIFT 정지 확정 연속 3회");

    est.clearState();
    EXPECT_FALSE(est.guard_escalation_fire_);
    EXPECT_TRUE(est.guard_escalation_cause_.empty());
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    // 출력 처리기를 바꾸기 전에 로깅을 먼저 초기화한다 — 첫 RCLCPP 매크로의 자동 초기화가 처리기를 되돌리지 않게
    if (rcutils_logging_initialize() != RCUTILS_RET_OK)
        return 1;
    return RUN_ALL_TESTS();
}
