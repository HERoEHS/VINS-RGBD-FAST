// [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 값 — 버퍼 단위 시험 + 실물 Estimator 배선 시험
//
// 결함: VINS 가 밀려 몇 초 전 프레임을 지금 처리할 때 바퀴 값은 '지금(도착한)' 값 하나뿐이라, '직진 뒤 멈춤'을
//   늦게 처리하면 거짓 정지 경보로 재부팅하고(11-30 #2), z 앵커 깃발이 이미 지워져 옛 앵커를 잘못 계승해 실제
//   이동을 되돌렸다(재생 재부팅 18건 중 13건). 고침: 바퀴를 헤더 시각과 함께 쌓아 두고 그 시각의 값을 꺼내 쓴다.
//   비트 스위치 wheel_frame_time(1 정지 경보·2 게이트/Bg_z/진단·4 시드 깃발·8 z 앵커), 0 이면 옛 동작 그대로.
//   설계: bag/analysis/vins_reinit_20261130/fix_frame_wheel/DESIGN.md §3·§4.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

// 이 시험은 가드 '정지' 판정용 바퀴 사전적분을 직접 쌓는다(WheelIntegrationBase::push_back). 그 머리 파일의
//   rightJacobianSO3(…, Jr) 출력 인자를 GCC 가 '초기화 안 됨'으로 잘못 본다 — 남의 머리 파일은 손대지 않고 여기서만 끈다.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include "../src/estimator/estimator.h"
#pragma GCC diagnostic pop
#include "../src/utility/frame_time_wheel.h"
#include "../src/utility/parameters.h"

namespace ftw = frame_time_wheel;

// ============================================================================
// 버퍼 단위 시험
// ============================================================================
TEST(FrameTimeWheel, InterpolatesAndReportsHoldMiss)
{
    ftw::FrameTimeWheel b;
    ftw::Pose           p;
    double              v = 0.0;
    EXPECT_EQ(b.poseAt(1.0, &p), ftw::Query::kMiss) << "비었으면 kMiss";
    EXPECT_EQ(b.speedAt(1.0, &v), ftw::Query::kMiss);
    EXPECT_FALSE(b.everPushed());
    EXPECT_DOUBLE_EQ(b.lastT(), -1.0);

    ASSERT_TRUE(b.push(1.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    ASSERT_TRUE(b.push(2.0, 1.0, 2.0, 0.5, 0.4, 0.3));
    EXPECT_EQ(b.poseAt(1.5, &p), ftw::Query::kOk);
    EXPECT_NEAR(p.x, 0.5, 1e-12);
    EXPECT_NEAR(p.y, 1.0, 1e-12);
    EXPECT_NEAR(p.yaw, 0.25, 1e-12);
    EXPECT_EQ(b.poseAt(2.0, &p), ftw::Query::kOk) << "마지막 표본 시각 자체는 범위 안";
    EXPECT_NEAR(p.x, 1.0, 1e-12);
    EXPECT_EQ(b.poseAt(1.0, &p), ftw::Query::kOk);
    EXPECT_NEAR(p.x, 0.0, 1e-12);
    EXPECT_EQ(b.poseAt(2.5, &p), ftw::Query::kHold);
    EXPECT_NEAR(p.y, 2.0, 1e-12) << "kHold 는 마지막 값";
    EXPECT_EQ(b.poseAt(0.5, &p), ftw::Query::kMiss);
    EXPECT_DOUBLE_EQ(b.lastT(), 2.0);
    EXPECT_TRUE(b.everPushed());
}

TEST(FrameTimeWheel, SpeedAtIsZeroOrderHold)
{
    ftw::FrameTimeWheel b;
    b.push(1.0, 0, 0, 0, 0.1, 0.0);
    b.push(2.0, 0, 0, 0, 0.7, 0.0);
    double v = 0.0;
    EXPECT_EQ(b.speedAt(1.0, &v), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(v, 0.1);
    EXPECT_EQ(b.speedAt(1.99, &v), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(v, 0.1) << "다음 표본 전까지는 앞 값(보간 안 함)";
    EXPECT_EQ(b.speedAt(2.0, &v), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(v, 0.7);
    EXPECT_EQ(b.speedAt(3.0, &v), ftw::Query::kHold);
    EXPECT_DOUBLE_EQ(v, 0.7);
    EXPECT_EQ(b.speedAt(0.9, &v), ftw::Query::kMiss);
}

// ±π 를 넘는 회전 — unwrap 값의 차가 실제 회전량이 된다
TEST(FrameTimeWheel, UnwrapsYawAcrossPi)
{
    ftw::FrameTimeWheel b;
    b.push(1.0, 0, 0, 3.0, 0, 0);
    b.push(2.0, 0, 0, -3.0, 0, 0);  // +0.283 rad 회전(π 를 넘음)
    ftw::Pose p0, p1;
    b.poseAt(1.0, &p0);
    b.poseAt(2.0, &p1);
    EXPECT_NEAR(p1.yaw - p0.yaw, 2.0 * M_PI - 6.0, 1e-12);
    // 한 바퀴 반: 0.1 rad 씩 94 걸음 = 9.4 rad, 원시값은 (−π, π] 로 감겨 들어온다
    ftw::FrameTimeWheel c;
    for (int k = 0; k <= 94; ++k)
        c.push(10.0 + 0.01 * k, 0, 0, std::remainder(0.1 * k, 2.0 * M_PI), 0, 0);
    ftw::Pose a, z;
    c.poseAt(10.0, &a);
    c.poseAt(10.94, &z);
    EXPECT_NEAR(z.yaw - a.yaw, 9.4, 1e-9);
    // 보간도 unwrap 값으로 — π 근처 두 표본 사이 중간은 π 근처여야 한다(0 근처가 아니라)
    ftw::FrameTimeWheel d;
    d.push(1.0, 0, 0, M_PI - 0.1, 0, 0);
    d.push(2.0, 0, 0, -M_PI + 0.1, 0, 0);
    ftw::Pose m;
    d.poseAt(1.5, &m);
    // ±π 어느 쪽으로 감기든 같은 방향이므로 cos 로 견준다(remainder 결과가 +π/−π 중 어디로 갈지는 반올림 운)
    EXPECT_NEAR(std::cos(m.yaw), -1.0, 1e-9) << m.yaw;
}

// [critic E2] yaw 가 NaN 인 표본은 그 표본만 NaN — 이어 세기 기준은 그대로라 다음 유한 표본들의 차가 실제 회전과 같다
TEST(FrameTimeWheel, NanYawKeepsUnwrapBase)
{
    ftw::FrameTimeWheel b;
    b.push(1.0, 0, 0, 3.0, 0, 0);
    b.push(2.0, 0, 0, std::nan(""), 0, 0);
    b.push(3.0, 0, 0, -3.1, 0, 0);  // 3.0 에서 +0.183 rad(π 넘음)
    b.push(4.0, 0, 0, -3.0, 0, 0);  // 다시 +0.1 rad
    ftw::Pose p1, p2, p3, p4;
    b.poseAt(1.0, &p1);
    b.poseAt(2.0, &p2);
    b.poseAt(3.0, &p3);
    b.poseAt(4.0, &p4);
    EXPECT_TRUE(std::isnan(p2.yaw)) << "NaN 표본 자리는 NaN";
    EXPECT_NEAR(p4.yaw - p3.yaw, 0.1, 1e-12) << "두 정상 표본의 차 = 실제 회전";
    EXPECT_NEAR(p3.yaw - p1.yaw, 2.0 * M_PI - 6.1, 1e-12) << "NaN 을 건너 마지막 유한 값에 이어 붙임";
    EXPECT_EQ(b.size(), 4u) << "NaN yaw 표본도 시각·위치·속도는 쓸모 있어 넣는다";
}

// [critic E1] 질의 시각이 NaN 이면 kMiss — 버퍼 밖(q_[size])을 읽지 않는다. 넣는 시각이 유한하지 않으면 버린다.
TEST(FrameTimeWheel, NanTimeIsMissAndRejected)
{
    ftw::FrameTimeWheel b;
    const double        nan = std::nan("");
    EXPECT_FALSE(b.push(nan, 0, 0, 0, 0, 0)) << "빈 버퍼에 NaN 시각이 첫 표본으로 들어가면 뒤가 모두 버려진다";
    EXPECT_FALSE(b.push(std::numeric_limits<double>::infinity(), 0, 0, 0, 0, 0));
    EXPECT_EQ(b.size(), 0u);
    b.push(1.0, 0, 0, 0, 0.2, 0.2);
    b.push(2.0, 1, 0, 0, 0.3, 0.3);
    ftw::Pose p;
    double    v = -1.0, m = -1.0;
    EXPECT_EQ(b.poseAt(nan, &p), ftw::Query::kMiss);
    EXPECT_EQ(b.speedAt(nan, &v), ftw::Query::kMiss);
    EXPECT_EQ(b.maxLinIn(nan, 2.0, &m), ftw::Query::kMiss);
    EXPECT_DOUBLE_EQ(v, -1.0) << "kMiss 는 출력을 건드리지 않는다";
    EXPECT_DOUBLE_EQ(m, -1.0);
    EXPECT_FALSE(b.push(nan, 0, 0, 0, 0, 0));
    EXPECT_EQ(b.size(), 2u);
}

TEST(FrameTimeWheel, RejectsNonIncreasingTime)
{
    ftw::FrameTimeWheel b;
    EXPECT_TRUE(b.push(1.0, 0, 0, 0, 0, 0));
    EXPECT_FALSE(b.push(1.0, 5, 5, 0, 0, 0)) << "같은 시각";
    EXPECT_FALSE(b.push(0.5, 5, 5, 0, 0, 0)) << "작은 시각";
    EXPECT_EQ(b.rejected(), 2);
    EXPECT_EQ(b.size(), 1u);
    ftw::Pose p;
    b.poseAt(1.0, &p);
    EXPECT_DOUBLE_EQ(p.x, 0.0);
}

TEST(FrameTimeWheel, TrimsSamplesOlderThanKeep)
{
    ftw::FrameTimeWheel b(1.0);
    for (int k = 0; k <= 30; ++k)
        b.push(0.1 * k, 0.1 * k, 0, 0, 0, 0);  // 0.0 ~ 3.0 s
    ftw::Pose p;
    EXPECT_EQ(b.poseAt(1.5, &p), ftw::Query::kMiss) << "보관(1 s)보다 오래된 표본은 지워졌다";
    EXPECT_EQ(b.poseAt(2.05, &p), ftw::Query::kOk);
    EXPECT_NEAR(p.x, 2.05, 1e-9);
    EXPECT_LE(b.size(), 12u);
    EXPECT_EQ(ftw::kKeepSec, 90.0) << "기본 보관 = 최대 밀림 21.3 s 의 4배 여유";
}

TEST(FrameTimeWheel, ClearEmptiesButRemembersEverPushed)
{
    ftw::FrameTimeWheel b;
    b.push(5.0, 1, 1, 3.0, 0.2, 0.2);
    b.clear();
    EXPECT_EQ(b.size(), 0u);
    EXPECT_TRUE(b.everPushed()) << "'바퀴 없는 설정' 가리기용이라 지우지 않는다";
    ftw::Pose p;
    EXPECT_EQ(b.poseAt(5.0, &p), ftw::Query::kMiss);
    EXPECT_TRUE(b.push(1.0, 0, 0, -3.0, 0, 0)) << "clear 뒤에는 옛 시각보다 작아도 받는다";
    b.poseAt(1.0, &p);
    EXPECT_DOUBLE_EQ(p.yaw, -3.0) << "unwrap 도 새로 시작";
}

TEST(FrameTimeWheel, MaxLinInBoundariesAndHold)
{
    ftw::FrameTimeWheel b;
    double              m = -1.0;
    EXPECT_EQ(b.maxLinIn(0.0, 1.0, &m), ftw::Query::kMiss);
    b.push(1.0, 0, 0, 0, 0.5, 0.0);  // speed 와 lin 은 따로(제자리 회전은 lin 0)
    b.push(2.0, 0, 0, 0, 0.3, 0.3);
    b.push(3.0, 0, 0, 0, 0.1, 0.1);
    b.push(4.0, 0, 0, 0, 0.0, 0.0);
    EXPECT_EQ(b.maxLinIn(1.5, 1.9, &m), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(m, 0.0) << "a 이하 마지막 표본(1.0)의 lin";
    EXPECT_EQ(b.maxLinIn(2.0, 2.0, &m), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(m, 0.3) << "a 에 딱 맞는 표본은 포함";
    EXPECT_EQ(b.maxLinIn(1.0, 2.0, &m), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(m, 0.3) << "b 에 딱 맞는 표본도 포함";
    EXPECT_EQ(b.maxLinIn(2.5, 3.5, &m), ftw::Query::kOk);
    EXPECT_DOUBLE_EQ(m, 0.3) << "a 앞 표본의 0차 유지";
    EXPECT_EQ(b.maxLinIn(3.5, 5.0, &m), ftw::Query::kHold);
    EXPECT_DOUBLE_EQ(m, 0.1) << "있는 데까지의 최대";
    EXPECT_EQ(b.maxLinIn(0.5, 2.0, &m), ftw::Query::kMiss) << "a 가 첫 표본보다 앞";
}

// 바퀴 콜백의 넣기 순서 — 기준 다시 잡기·틈 재시작이면 옛 이력을 지운 뒤 넣는다
TEST(FrameTimeWheel, PushAfterGateClearsOnRebaseOrGap)
{
    ftw::FrameTimeWheel b;
    b.push(100.0, 0, 0, 0, 0, 0);
    EXPECT_FALSE(ftw::pushAfterGate(b, false, false, 50.0, 1, 0, 0, 0, 0));
    EXPECT_EQ(b.size(), 1u) << "그냥이면 작은 시각은 버림";
    EXPECT_TRUE(ftw::pushAfterGate(b, true, false, 50.0, 1, 0, 0, 0, 0));
    EXPECT_EQ(b.size(), 1u);
    EXPECT_DOUBLE_EQ(b.lastT(), 50.0) << "REBASE: 지우고 새 시간축 표본";
    EXPECT_TRUE(ftw::pushAfterGate(b, false, true, 10.0, 2, 0, 0, 0, 0));
    EXPECT_DOUBLE_EQ(b.lastT(), 10.0) << "WHEEL 틈 재시작도 같다";
    EXPECT_FALSE(ftw::pushAfterGate(b, false, false, 10.5, 3, 0, 0, 0, 0));
    EXPECT_EQ(b.size(), 2u);
}

// ============================================================================
// 실물 Estimator 배선
// ============================================================================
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

void ClearLogs()
{
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_logs.clear();
}

class FtwWiring : public ::testing::Test
{
protected:
    void SetUp() override
    {
        Set(WHEEL_FRAME_TIME, 0);
        Set(USE_STILL_DRIFT_GUARD, 1);
        Set(STILL_DRIFT_MAX, 0.03);
        Set(STILL_DRIFT_WINDOW_SEC, 1.0);
        Set(STILL_CHECK_DURATION_SEC, 2.0);
        Set(STILL_CHECK_XY_TOL, 0.01);
        Set(STILL_CHECK_YAW_TOL_DEG, 2.0);
        Set(STILL_DRIFT_CONSEC, 3);
        Set(STILL_DRIFT_GYRO_BUSY, 0.05);
        Set(STILL_DRIFT_LEG_GATE_EXTEND_SEC, -1.0);
        // 슬라이드 가드는 이 시험과 무관 — 문턱을 크게 둬 위치를 건드리지 않게
        Set(POS_SLIDE_GUARD_THRESH, 100.0);
        Set(POS_SLIDE_GUARD_STILL_THRESH, 100.0);
        Set(YAW_SLIDE_GUARD_THRESH, 10.0);
        Set(YAW_SLIDE_GUARD_STILL_THRESH, 10.0);
        Set(GUARD_ESCALATION_MAX, 0);
        Set(USE_STILL_CUM_GUARD, 0);
        Set(STILL_CUM_XY_MAX, 0.03);
        Set(STILL_CUM_Z_MAX, 0.0);
        Set(STILL_CUM_YAW_MAX_DEG, 0.0);
        Set(USE_EVENT_GATING, 0);
        Set(USE_BGZ_LOCK, 0);
        Set(REBOOT_SEED_BRIDGE_ALIGN, 1);
        Set(REBOOT_SEED_BRIDGE_ORIGIN, 1);
        rcutils_logging_set_output_handler(CaptureLog);
        ClearLogs();
    }
    void TearDown() override
    {
        for (auto it = restore_.rbegin(); it != restore_.rend(); ++it)
            (*it)();
    }
    template <class T, class U>
    void Set(T &g, U v)
    {
        const T old = g;
        restore_.push_back([&g, old]() { g = old; });
        g = static_cast<T>(v);
    }

    static void Prepare(Estimator &est)
    {
        est.td       = 0.0;
        est.td_wheel = 0.0;
    }
    // 프레임 하나에 가드 한 번 — 앞 프레임 시각이 창 안에 남게(ref ≥ 0) Headers 를 민다. 창 전체를 같은
    //   VINS 위치로 둔다(슬라이드 없음).
    static void GuardFrame(Estimator &est, double t, double vins_x)
    {
        est.frame_count = WINDOW_SIZE;
        est.Headers[WINDOW_SIZE - 1] = est.yaw_guard_prev_stamp_ > 0.0 ? est.yaw_guard_prev_stamp_ : t - 0.1;
        est.Headers[WINDOW_SIZE]     = t;
        for (int i = 0; i <= WINDOW_SIZE; ++i)
        {
            est.Ps[i] = Eigen::Vector3d(vins_x, 0.0, 0.0);
            est.Rs[i] = Eigen::Matrix3d::Identity();
            est.Vs[i] = Eigen::Vector3d::Zero();
        }
        est.gaugeSlideGuard();
    }
    // 바퀴 이력을 0.02 s 간격으로 — fx(t)·fyaw(t)·속도 fv(t)
    static void FillWheel(Estimator &est, double t0, double t1, const std::function<double(double)> &fx,
                          const std::function<double(double)> &fv,
                          const std::function<double(double)> &fyaw = [](double) { return 0.0; })
    {
        const int n = static_cast<int>(std::lround((t1 - t0) / 0.02));
        for (int k = 0; k <= n; ++k)
        {
            const double t = t0 + 0.02 * k;
            est.frame_wheel_.push(t, fx(t), 0.0, fyaw(t), fv(t), fv(t));
        }
    }
    static void SetNowWheel(Estimator &est, double x, double yaw = 0.0)
    {
        est.latest_wheel_x_.store(x);
        est.latest_wheel_y_.store(0.0);
        est.latest_wheel_yaw_.store(yaw);
    }

    std::vector<std::function<void()>> restore_;
};

// '직진 0.2 m/s 6 s → 멈춤' 을 5~11 s 늦게 처리 — 지금 바퀴는 섰다
double DriveX(double t) { return 0.2 * (std::min(std::max(t, 100.0), 106.0) - 100.0); }
double DriveV(double t) { return (t >= 100.0 && t < 106.0) ? 0.2 : 0.0; }

}  // namespace

// 밀림 꼴: 비트 0 은 지금 바퀴(정지)로 지속 정지가 서서 VINS 의 정상 이동을 폭주로 보고 발동, 비트 1 은 프레임 시각
//   바퀴(주행)라 안 선다.
TEST_F(FtwWiring, LaggedStopFalseAlarmOnlyWithBitZero)
{
    for (int bits : {0, 1})
    {
        WHEEL_FRAME_TIME = bits;
        ClearLogs();
        Estimator est;
        Prepare(est);
        FillWheel(est, 99.0, 111.0, DriveX, DriveV);
        SetNowWheel(est, DriveX(111.0));
        for (int k = 0; k <= 60; ++k)
        {
            const double t = 100.0 + 0.1 * k;
            GuardFrame(est, t, DriveX(t));
            if (est.guard_escalation_fire_)
                break;
        }
        if (bits == 0)
        {
            EXPECT_TRUE(est.guard_escalation_fire_) << "옛 동작은 밀린 '직진 뒤 멈춤'에 거짓 경보";
            EXPECT_EQ(CountLogs("[STILL-DRIFT] t="), 1);
            EXPECT_EQ(LastLog("[STILL-DRIFT] t=").find("프레임바퀴창"), std::string::npos) << "비트 0 은 꼬리 없음";
        }
        else
        {
            EXPECT_FALSE(est.guard_escalation_fire_) << "프레임 시각 바퀴는 주행 — 지속 정지가 아니다";
            EXPECT_EQ(est.still_drift_consec_, 0);
            EXPECT_EQ(CountLogs("[STILL-DRIFT] t="), 0);
            EXPECT_EQ(CountLogs("[WHEEL-FT]"), 0) << "버퍼에 다 있으니 쉬지 않는다";
        }
    }
}

// 거울 꼴: 프레임 시각은 정지 + 지금 바퀴는 주행 + VINS 가 3 cm 넘게 흐름 → 비트 1 은 발동(밀림 중 진짜 경보가 느는
//   쪽을 고정), 비트 0 은 지금 바퀴가 움직여 지속 정지가 안 서서 놓친다.
TEST_F(FtwWiring, LaggedRealDriftCaughtOnlyWithBitOne)
{
    const auto fx = [](double t) { return t <= 204.5 ? 5.0 : 5.0 + 0.2 * (t - 204.5); };
    const auto fv = [](double t) { return t <= 204.5 ? 0.0 : 0.2; };
    for (int bits : {0, 1})
    {
        WHEEL_FRAME_TIME = bits;
        ClearLogs();
        Estimator est;
        Prepare(est);
        FillWheel(est, 199.0, 214.0, fx, fv);
        for (int k = 0; k <= 40; ++k)
        {
            const double t = 200.0 + 0.1 * k;
            SetNowWheel(est, fx(t + 6.0));  // 지금 도착한 바퀴 = 6 s 뒤(주행 중)
            GuardFrame(est, t, 0.1 * (t - 200.0));  // 로봇은 섰는데 VINS 가 0.1 m/s 로 흐름
            if (est.guard_escalation_fire_)
                break;
        }
        if (bits == 1)
        {
            EXPECT_TRUE(est.guard_escalation_fire_);
            const std::string l = LastLog("[STILL-DRIFT] t=");
            EXPECT_NE(l.find(" 프레임바퀴창=0.0mm/0.0° 밀림="), std::string::npos) << l;
            EXPECT_NE(l.find("조기 재초기화 요청 프레임바퀴창="), std::string::npos) << "꼬리는 줄 끝에: " << l;
        }
        else
        {
            EXPECT_FALSE(est.guard_escalation_fire_);
        }
    }
}

// kMiss: 프레임 시각 바퀴가 없으면 쉰다 — 이력 안 넣음·연속 0·경보 없음·쉼 로그 분당 한 번(센서 시각)
TEST_F(FtwWiring, MissingFrameWheelSkipsGuard)
{
    WHEEL_FRAME_TIME = ftw::kBitStillAlarm;
    Estimator est;
    Prepare(est);
    FillWheel(est, 300.0, 310.0, [](double) { return 0.0; }, [](double) { return 0.0; });
    SetNowWheel(est, 0.0);
    GuardFrame(est, 299.0, 0.0);  // 첫 프레임은 기준만(ref 없음)
    est.still_drift_consec_ = 2;
    for (int k = 1; k <= 9; ++k)
        GuardFrame(est, 299.0 + 0.1 * k, 0.5 * k);  // VINS 가 크게 흘러도
    EXPECT_EQ(est.still_drift_consec_, 0);
    EXPECT_TRUE(est.still_drift_hist_.empty()) << "쉰 프레임은 이력에 넣지 않는다";
    EXPECT_FALSE(est.guard_escalation_fire_);
    EXPECT_EQ(est.ft_still_skip_cnt_, 9);
    EXPECT_EQ(CountLogs("[WHEEL-FT] 정지 경보 쉼 — 프레임 시각 바퀴 없음 (누적 1)"), 1);
    EXPECT_EQ(CountLogs("[WHEEL-FT]"), 1) << "분당 한 번";
    EXPECT_EQ(CountLogs("[STILL-DRIFT"), 0) << "쉼 줄에는 [STILL-DRIFT] 태그를 쓰지 않는다";
}

// kHold: 질의 시각이 버퍼 끝보다 뒤면 마지막 값 — 정지로 이어 보고 진짜 흐름은 잡는다
TEST_F(FtwWiring, HoldUsesLastWheelValue)
{
    WHEEL_FRAME_TIME = ftw::kBitStillAlarm;
    Estimator est;
    Prepare(est);
    FillWheel(est, 395.0, 400.0, [](double) { return 1.0; }, [](double) { return 0.0; });
    SetNowWheel(est, 1.0);
    for (int k = 0; k <= 40 && !est.guard_escalation_fire_; ++k)
        GuardFrame(est, 401.0 + 0.1 * k, 0.1 * k * 0.1);
    EXPECT_TRUE(est.guard_escalation_fire_);
    EXPECT_EQ(est.ft_still_skip_cnt_, 0);
    EXPECT_NE(LastLog("[STILL-DRIFT] t=").find("밀림=-"), std::string::npos) << "버퍼 끝보다 뒤라 밀림이 음수";
}

// ±π: 비트 1 은 unwrap 차로 회전을 센다 — π 를 넘는 7° 회전은 정지가 아니고, 한 바퀴 돈 제자리 회전도 정지가 아니다
TEST_F(FtwWiring, YawGateAcrossPi)
{
    WHEEL_FRAME_TIME = ftw::kBitStillAlarm;
    const auto zero = [](double) { return 0.0; };
    // (가) 대조: 회전 없음 → 흐름 0.1 m/s 이면 발동
    {
        Estimator est;
        Prepare(est);
        FillWheel(est, 499.0, 503.0, zero, zero, [](double) { return 175.0 * M_PI / 180.0; });
        for (int k = 0; k <= 24 && !est.guard_escalation_fire_; ++k)
            GuardFrame(est, 500.0 + 0.1 * k, 0.01 * k);
        EXPECT_TRUE(est.guard_escalation_fire_) << "대조 판이 발동해야 아래 두 판의 '안 함'이 뜻을 가진다";
    }
    // (나) [critic R4] 500.5~500.6 s 에 179.5° → −179.5°(실제 +1°, ±180° 를 넘음, 문턱 2° 안): 정지가 맞으니 VINS 가
    //   흐르면 울려야 한다. 원시값 차(359°)로 셌다면 '회전 중'으로 보고 울리지 않는다 — 맞고 틀림이 갈리는 판.
    {
        Estimator est;
        Prepare(est);
        FillWheel(est, 499.0, 503.0, zero, zero, [](double t) {
            const double deg = t <= 500.5 ? 179.5 : (t >= 500.6 ? 180.5 : 179.5 + 10.0 * (t - 500.5));
            return std::remainder(deg * M_PI / 180.0, 2.0 * M_PI);
        });
        for (int k = 0; k <= 24 && !est.guard_escalation_fire_; ++k)
            GuardFrame(est, 500.0 + 0.1 * k, 0.01 * k);
        EXPECT_TRUE(est.guard_escalation_fire_) << "±180° 를 넘는 1° 는 정지 — unwrap 차로 세야 울린다";
        EXPECT_NE(LastLog("[STILL-DRIFT] t=").find("/1.0° 밀림="), std::string::npos) << LastLog("[STILL-DRIFT] t=");
    }
    // (다) 2 s 에 한 바퀴 도는 제자리 회전: 원시값 차는 0 근처지만 unwrap 차는 360° 근처
    {
        Estimator est;
        Prepare(est);
        FillWheel(est, 599.0, 610.0, zero, zero,
                  [](double t) { return std::remainder(M_PI * (t - 600.0), 2.0 * M_PI); });
        for (int k = 0; k <= 60; ++k)
            GuardFrame(est, 600.0 + 0.1 * k, 0.01 * k);
        EXPECT_FALSE(est.guard_escalation_fire_);
    }
}

namespace
{
// 워밍업 게이트 정지 실증 수 — IMU 표본 50개(0.25 s)를 processIMU 로 넣는다
int GateStreak(int bits, double now_speed, double buf_speed, bool buf_cover, long *miss = nullptr)
{
    WHEEL_FRAME_TIME = bits;
    Estimator est;
    est.td_wheel = 0.0;
    warmup_init_gate::Params gp;
    gp.still_samples  = 1000;  // 끝까지 READY 가 안 되게 — 실증 수만 센다
    gp.imu_samples    = 100;
    gp.moving_samples = 0;
    gp.budget_samples = 0;
    est.warmup_gate_.setParams(gp);
    if (buf_cover)
        for (int k = 0; k <= 200; ++k)
            est.frame_wheel_.push(99.0 + 0.01 * k, 0, 0, 0, buf_speed, buf_speed);
    est.last_wheel_speed_.store(now_speed);
    const Eigen::Vector3d acc(0, 0, 9.8), gyr(0, 0, 0.001);
    for (int i = 0; i < 50; ++i)
    {
        est.cur_imu_t_ = 100.0 + 0.005 * i;
        est.processIMU(0.005, acc, gyr);
    }
    if (miss)
        *miss = est.ft_speed_miss_cnt_;
    return est.warmup_gate_.stillStreak();
}
}  // namespace

// 게이트: 정지 IMU + 지금 바퀴 주행 → 비트 0 은 정지 실증이 안 쌓이고, 비트 2 는 쌓인다
TEST_F(FtwWiring, GateStillImuWithMovingNowWheel)
{
    EXPECT_EQ(GateStreak(0, 0.5, 0.0, true), 0);
    EXPECT_EQ(GateStreak(ftw::kBitGate, 0.5, 0.0, true), 50);
}

// 게이트 반대 방향(더 중요): 주행 중 IMU 표본 + 지금 바퀴는 정지 → 비트 0 은 정지 실증이 쌓이고(잘못 READY 쪽),
//   비트 2 는 안 쌓인다 — 움직이는 중 init 을 막는 쪽
TEST_F(FtwWiring, GateMovingImuWithStoppedNowWheel)
{
    EXPECT_EQ(GateStreak(0, 0.0, 0.3, true), 50);
    EXPECT_EQ(GateStreak(ftw::kBitGate, 0.0, 0.3, true), 0);
}

// 게이트 kMiss: 표본 시각 바퀴가 없으면 지금 값으로 물러선다(옛 동작과 같다), 물러선 수를 센다·경고는 분당 한 번
TEST_F(FtwWiring, GateMissFallsBackToNowValue)
{
    long miss = 0;
    EXPECT_EQ(GateStreak(ftw::kBitGate, 0.5, 0.0, false, &miss), GateStreak(0, 0.5, 0.0, false));
    EXPECT_GT(miss, 0);
    EXPECT_EQ(CountLogs("[WHEEL-FT] IMU 시각 바퀴 없음 — 지금 값 씀 (누적 1)"), 1);
    EXPECT_EQ(CountLogs("[WHEEL-FT] IMU 시각 바퀴 없음"), 1) << "분당 한 번";
    EXPECT_EQ(GateStreak(ftw::kBitGate, 0.0, 0.0, false), 50);
}

// [INIT-DIAG] 바퀴움직임 칸(비트 2) — 게이트가 본 값과 같은 'IMU 표본 시각 바퀴'
TEST_F(FtwWiring, InitDiagWheelColumnFollowsGateBit)
{
    for (int bits : {0, ftw::kBitGate})
    {
        WHEEL_FRAME_TIME = bits;
        Estimator est;
        for (int k = 0; k <= 100; ++k)
            est.frame_wheel_.push(99.5 + 0.01 * k, 0, 0, 0, 0.3, 0.3);  // 그 시각엔 주행
        est.last_wheel_speed_.store(0.0);                              // 지금은 정지
        for (int i = 0; i < 20; ++i)
            est.feedInitDiag(100.0 + 0.005 * i, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d::Zero());
        EXPECT_EQ(est.init_motion_diag_.sessionStats().wheel_moving, bits ? 20 : 0) << bits;
    }
}

namespace
{
// 시드 다리 누적기 깃발(비트 4) — 자이로 0.01 rad/s(문 0.02 아래)라 '바퀴 움직임' 깃발이 선 블록만 더해진다
double SeedMotionYaw(int bits)
{
    WHEEL_FRAME_TIME = bits;
    Estimator est;
    est.td_wheel = 0.0;
    for (int k = 0; k <= 100; ++k)
        est.frame_wheel_.push(99.5 + 0.01 * k, 0, 0, 0, 0.3, 0.3);
    est.last_wheel_speed_.store(0.0);
    for (int i = 0; i < 30; ++i)
    {
        est.cur_imu_t_ = 100.0 + 0.005 * i;
        est.processIMU(0.005, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.01));
    }
    return est.seed_motion_yaw_.value();
}
}  // namespace

TEST_F(FtwWiring, SeedMotionFlagUsesSampleTimeWheel)
{
    // 블록(0.1 s) 하나가 바퀴 깃발로 열리면 0.01 × 0.1 = 0.001 rad 가 더해진다
    EXPECT_NEAR(SeedMotionYaw(ftw::kBitSeedFlag) - SeedMotionYaw(0), 0.001, 2e-4);
}

// clearState 가 m_imu 를 쥔 채 버린 표본을 먹이는 길(비트 4): 교착 없이 끝나고, 그 표본 시각의 바퀴를 쓴다
TEST_F(FtwWiring, ClearStateFeedsDiscardedSamplesWithSampleTimeWheel)
{
    double v[2];
    int    idx = 0;
    for (int bits : {0, ftw::kBitSeedFlag})
    {
        WHEEL_FRAME_TIME = bits;
        Estimator est;
        est.td_wheel = 0.0;
        for (int k = 0; k <= 100; ++k)
            est.frame_wheel_.push(99.5 + 0.01 * k, 0, 0, 0, 0.3, 0.3);
        est.last_wheel_speed_.store(0.0);
        est.seed_pending_ = true;
        for (int i = 0; i < 30; ++i)
            est.inputIMU(100.0 + 0.005 * i, Eigen::Vector3d(0, 0, 9.8), Eigen::Vector3d(0, 0, 0.01));
        est.clearState();
        EXPECT_EQ(est.seed_disc_n_, 30);
        EXPECT_EQ(est.frame_wheel_.size(), 101u) << "바퀴 버퍼는 clearState 에서 비우지 않는다";
        v[idx++] = est.seed_timed_yaw_.value();
    }
    EXPECT_NEAR(v[1] - v[0], 0.001, 2e-4);
}

// clearState: 새 깃발·직전 프레임 바퀴 시각을 되돌린다
TEST_F(FtwWiring, ClearStateResetsZAnchorFrameState)
{
    WHEEL_FRAME_TIME = ftw::kBitZAnchor;
    Estimator est;
    est.z_anchor_wheel_moved_ft_ = true;
    est.ft_prev_frame_wheel_t_   = 123.0;
    est.clearState();
    EXPECT_FALSE(est.z_anchor_wheel_moved_ft_);
    EXPECT_DOUBLE_EQ(est.ft_prev_frame_wheel_t_, -1.0);
}

// ---- z 앵커 계승(비트 8) ----
namespace
{
// '정지' 판정에 필요한 사전적분 — IMU 정온 + 바퀴 정지/주행. 소유는 시험이 하고, 끝나면 Estimator 쪽 포인터를 비운다.
struct GuardPreints
{
    std::unique_ptr<IntegrationBase>      imu;
    std::unique_ptr<WheelIntegrationBase> still, moving;
    GuardPreints()
    {
        const Eigen::Vector3d z = Eigen::Vector3d::Zero(), g(0, 0, 9.8);
        imu = std::make_unique<IntegrationBase>(g, z, z, z);
        for (int i = 0; i < 20; ++i)
            imu->push_back(0.005, g, z);
        still = std::make_unique<WheelIntegrationBase>(z, z, 1.0, 1.0, 1.0, 0.0);
        still->push_back(0.1, z, z);
        moving = std::make_unique<WheelIntegrationBase>(Eigen::Vector3d(0.2, 0, 0), z, 1.0, 1.0, 1.0, 0.0);
        moving->push_back(0.1, Eigen::Vector3d(0.2, 0, 0), z);
    }
};

// '정지 1.5 s → 곧게 0.6 m(102~105 s) → 정지' 를 5 s 늦게 처리한다. 움직임은 첫 래치를 처리하기 전에 이미 도착해
//   옛 깃발을 세웠다가 그 래치에서 지워진다(그래서 옛 동작은 둘째 정지에서 옛 앵커를 계승). 둘째 래치 뒤 VINS 위치를
//   돌려준다(되돌림 = 0.6 − 그 값). last_k: 마지막 프레임 = 100 + 0.1·last_k s.
double LaggedAnchorRun(int bits, bool fill_buffer, double buffer_from, std::string *second_latch, int last_k = 70)
{
    WHEEL_FRAME_TIME = bits;
    ClearLogs();
    Estimator est;
    est.td       = 0.0;
    est.td_wheel = 0.0;
    est.latest_leg_valid_.store(true);
    est.latest_leg_l_.store(0.0);
    est.latest_leg_r_.store(0.0);
    if (fill_buffer)
    {
        const int n = static_cast<int>(std::lround((112.0 - buffer_from) / 0.02));
        for (int k = 0; k <= n; ++k)
        {
            const double t = buffer_from + 0.02 * k;
            const double v = (t >= 102.0 && t < 105.0) ? 0.2 : 0.0;
            est.frame_wheel_.push(t, 0.2 * (std::min(std::max(t, 102.0), 105.0) - 102.0), 0.0, 0.0, v, v);
        }
    }
    est.z_anchor_wheel_moved_.store(true);  // 102~105 s 움직임이 이미 도착함(지금 값 깃발)
    GuardPreints pre;
    est.pre_integrations[WINDOW_SIZE] = pre.imu.get();
    double last_x = 0.0;
    for (int k = 0; k <= last_k; ++k)
    {
        const double t      = 100.0 + 0.1 * k;
        const bool   moving = (t >= 102.0 - 1e-9 && t < 105.0 - 1e-9);
        est.pre_integrations_wheel[WINDOW_SIZE] = moving ? pre.moving.get() : pre.still.get();
        const double vins_x = 0.2 * (std::min(std::max(t, 102.0), 105.0) - 102.0);
        if (WHEEL_FRAME_TIME & ftw::kBitZAnchor)
            est.updateZAnchorFrameWheel(t + est.td - est.td_wheel);  // processImage 가 프레임마다 하는 일
        est.frame_count = WINDOW_SIZE;
        est.Headers[WINDOW_SIZE - 1] = est.yaw_guard_prev_stamp_ > 0.0 ? est.yaw_guard_prev_stamp_ : t - 0.1;
        est.Headers[WINDOW_SIZE]     = t;
        for (int i = 0; i <= WINDOW_SIZE; ++i)
        {
            est.Ps[i] = Eigen::Vector3d(vins_x, 0.0, 0.0);
            est.Rs[i] = Eigen::Matrix3d::Identity();
            est.Vs[i] = Eigen::Vector3d::Zero();
        }
        est.gaugeSlideGuard();
        last_x = est.Ps[WINDOW_SIZE].x();
    }
    est.pre_integrations[WINDOW_SIZE]       = nullptr;  // 소유는 시험 쪽(GuardPreints)
    est.pre_integrations_wheel[WINDOW_SIZE] = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        int n = 0;
        for (const auto &l : g_logs)
            if (l.find("[CUM-GUARD] t=") != std::string::npos && l.find("앵커 xy") != std::string::npos &&
                ++n == 2 && second_latch)
                *second_latch = l;
    }
    return last_x;
}
}  // namespace

TEST_F(FtwWiring, LaggedAnchorInheritsOnlyWithBitZero)
{
    USE_STILL_CUM_GUARD   = 1;
    USE_STILL_DRIFT_GUARD = 0;
    std::string latch0, latch8;
    const double x0 = LaggedAnchorRun(0, true, 99.0, &latch0);
    const double x8 = LaggedAnchorRun(ftw::kBitZAnchor, true, 99.0, &latch8);
    EXPECT_NE(latch0.find("앵커 xy 계승"), std::string::npos) << latch0;
    EXPECT_NE(latch0.find("wheel_mv=0"), std::string::npos) << latch0;
    EXPECT_GT(0.6 - x0, 0.5) << "옛 동작: 옛 앵커를 계승해 실제 이동 0.6 m 를 되돌림";
    EXPECT_NE(latch8.find("앵커 xy 신규"), std::string::npos) << latch8;
    EXPECT_NE(latch8.find("wheel_mv=1"), std::string::npos) << latch8;
    EXPECT_NEAR(x8, 0.6, 1e-9) << "비트 8: 앵커 뒤 병진을 프레임 시각으로 봐 신규 — 되돌림 0";
}

// 바퀴 버퍼에 그 구간이 없으면(kMiss) '움직였음' — 신규. 바퀴를 한 번도 받지 못한 설정은 옛 깃발을 따른다.
TEST_F(FtwWiring, LaggedAnchorMissIsMovedAndNoWheelFollowsOldFlag)
{
    USE_STILL_CUM_GUARD   = 1;
    USE_STILL_DRIFT_GUARD = 0;
    std::string latch_miss, latch_none;
    const double x_miss = LaggedAnchorRun(ftw::kBitZAnchor, true, 106.0, &latch_miss);
    EXPECT_NE(latch_miss.find("앵커 xy 신규"), std::string::npos) << latch_miss;
    EXPECT_NEAR(x_miss, 0.6, 1e-9);
    const double x_none = LaggedAnchorRun(ftw::kBitZAnchor, false, 0.0, &latch_none);
    EXPECT_NE(latch_none.find("앵커 xy 계승"), std::string::npos) << "바퀴 없음 → 옛 깃발: " << latch_none;
    EXPECT_GT(0.6 - x_none, 0.5);
}

namespace
{
// 로그 줄에서 key 바로 뒤 숫자(없으면 NaN)
double NumAfter(const std::string &l, const std::string &key)
{
    const auto p = l.find(key);
    return p == std::string::npos ? std::nan("") : std::strtod(l.c_str() + p + key.size(), nullptr);
}
}  // namespace

// [critic R3] '13건 사슬' 끝까지: 비트 1(정지 경보만 프레임 시각)은 주행 중 거짓 경보는 없지만, 앵커는 옛 깃발이라
//   둘째 정지에서 옛 앵커를 계승 → CUM-GUARD 가 0.6 m 를 되돌림 → 그 되돌림을 VINS 이동으로 보고 [STILL-DRIFT].
//   비트 9(1+8)는 신규 앵커라 되돌림도 경보도 없다. 비트 0 은 지금 바퀴(정지)로 판정해 울린다.
TEST_F(FtwWiring, LaggedAnchorChainFiresStillDriftOnlyWithoutBit8)
{
    Set(USE_STILL_CUM_GUARD, 1);
    Set(USE_STILL_DRIFT_GUARD, 1);
    Set(STILL_CHECK_DURATION_SEC, 1.0);  // 둘째 래치(정지 15 solve ≈ 106.4 s) 직후 창이 정지 구간 안에 들게
    std::string latch1;
    LaggedAnchorRun(ftw::kBitStillAlarm, true, 99.0, &latch1, 80);
    EXPECT_NE(latch1.find("앵커 xy 계승"), std::string::npos) << latch1;
    const std::string fire1 = LastLog("[STILL-DRIFT] t=");
    ASSERT_FALSE(fire1.empty()) << "되돌림을 VINS 이동으로 보고 울려야 한다";
    EXPECT_EQ(CountLogs("[STILL-DRIFT] t="), 1);
    EXPECT_GE(NumAfter(fire1, "t="), NumAfter(latch1, "t=")) << "경보는 둘째 래치(되돌림) 뒤: " << fire1;

    std::string latch9;
    const double x9 = LaggedAnchorRun(ftw::kBitStillAlarm | ftw::kBitZAnchor, true, 99.0, &latch9, 80);
    EXPECT_NE(latch9.find("앵커 xy 신규"), std::string::npos) << latch9;
    EXPECT_EQ(CountLogs("[STILL-DRIFT] t="), 0) << LastLog("[STILL-DRIFT] t=");
    EXPECT_NEAR(x9, 0.6, 1e-9);

    LaggedAnchorRun(0, true, 99.0, nullptr, 80);
    EXPECT_GE(CountLogs("[STILL-DRIFT] t="), 1) << "비트 0: 옛 동작은 울린다";
}

// [critic R1] 시각 규약 — IMU 표본은 'IMU 시각 − td_wheel'. td·td_wheel 을 0 이 아니게 두고, 맞는 식에서만 정지·주행이
//   갈리게 바퀴 계단(바퀴 시계 100.0 부터 주행)을 놓는다.
TEST_F(FtwWiring, TimeConventionSpeedUsesImuMinusTdWheel)
{
    WHEEL_FRAME_TIME = ftw::kBitGate;
    Estimator est;
    est.td       = 0.3;
    est.td_wheel = 0.5;
    for (int k = 0; k <= 400; ++k)
    {
        const double t = 98.0 + 0.01 * k;
        const double s = t >= 100.0 ? 0.3 : 0.0;
        est.frame_wheel_.push(t, 0, 0, 0, s, s);
    }
    est.last_wheel_speed_.store(0.9);  // 물러서면 0.9 가 나와 구별된다
    // IMU 100.3 → 바퀴 99.8: 정지. 부호를 틀리면(+0.5) 100.8, td_wheel 을 빼먹으면 100.3 → 둘 다 주행.
    EXPECT_DOUBLE_EQ(est.wheelSpeedAt(100.3, ftw::kBitGate), 0.0);
    // IMU 100.6 → 바퀴 100.1: 주행. IMU 표본에 td 까지 빼면(−0.8) 99.8 → 정지.
    EXPECT_DOUBLE_EQ(est.wheelSpeedAt(100.6, ftw::kBitGate), 0.3);
    EXPECT_EQ(est.ft_speed_miss_cnt_, 0);
}

// [critic R1] 프레임은 '헤더 + td − td_wheel'. 버퍼가 바퀴 시계 200.05 부터라, 맞는 식이면 헤더 200.0·200.1·200.2 세
//   프레임만 쉰다(질의 199.8·199.9·200.0). 부호를 틀리거나 td_wheel 을 빼먹으면 0, td 를 빼먹으면 6. 밀림 꼬리도 같은 식.
TEST_F(FtwWiring, TimeConventionGuardUsesHeaderPlusTdMinusTdWheel)
{
    WHEEL_FRAME_TIME = ftw::kBitStillAlarm;
    Estimator est;
    est.td       = 0.3;
    est.td_wheel = 0.5;
    FillWheel(est, 200.05, 214.05, [](double) { return 5.0; }, [](double) { return 0.0; });
    SetNowWheel(est, 9.0);
    GuardFrame(est, 199.9, 0.0);  // 첫 프레임은 기준만(ref 없음)
    for (int k = 0; k <= 50 && !est.guard_escalation_fire_; ++k)
    {
        const double t = 200.0 + 0.1 * k;
        GuardFrame(est, t, 0.1 * (t - 200.0));  // 로봇은 섰는데 VINS 가 0.1 m/s 로 흐름
    }
    EXPECT_EQ(est.ft_still_skip_cnt_, 3);
    ASSERT_TRUE(est.guard_escalation_fire_);
    const std::string l = LastLog("[STILL-DRIFT] t=");
    const double      t_fire = NumAfter(l, "t=");
    EXPECT_NEAR(NumAfter(l, "밀림="), 214.05 - (t_fire + 0.3 - 0.5), 0.006) << l;
}

namespace
{
// [critic R2] Bg_z 잠금 정지 실측(비트 2) — 정지 표본이 이어 쌓였는지(bgz_rest_.ready)로 still_now 를 본다
bool BgzRestReady(int bits, double now_speed, double buf_speed)
{
    WHEEL_FRAME_TIME = bits;
    Estimator est;
    est.td_wheel    = 0.0;
    est.solver_flag = Estimator::NON_LINEAR;
    for (int k = 0; k <= 200; ++k)
        est.frame_wheel_.push(99.0 + 0.01 * k, 0, 0, 0, buf_speed, buf_speed);
    est.last_wheel_speed_.store(now_speed);
    const Eigen::Vector3d acc(0, 0, 9.8), gyr(0, 0, 0.001);
    for (int i = 0; i < 50; ++i)
    {
        est.cur_imu_t_ = 100.0 + 0.005 * i;
        est.processIMU(0.005, acc, gyr);
    }
    return est.bgz_rest_.ready(0.2);  // 50 표본·0.245 s 가 끊김 없이 정지면 참
}
}  // namespace

TEST_F(FtwWiring, BgzStillUsesSampleTimeWheel)
{
    Set(USE_BGZ_LOCK, 1);
    Set(BGZ_RELOCK_WIN_SEC, 10.0);  // 보관 창(0 이면 표본 하나만 남아 ready 가 늘 거짓)
    // 정지 IMU + 지금 바퀴 주행: 비트 0 은 정지 실측이 안 쌓이고, 비트 2 는 쌓인다
    EXPECT_FALSE(BgzRestReady(0, 0.5, 0.0));
    EXPECT_TRUE(BgzRestReady(ftw::kBitGate, 0.5, 0.0));
    // 주행 중 IMU 표본 + 지금 바퀴 정지: 비트 0 은 쌓이고(잘못 잠글 쪽), 비트 2 는 안 쌓인다
    EXPECT_TRUE(BgzRestReady(0, 0.0, 0.3));
    EXPECT_FALSE(BgzRestReady(ftw::kBitGate, 0.0, 0.3));
}

// 비트 0 동일성: 버퍼에 반대 값을 넣어도 판정은 '지금' 값을 따른다
TEST_F(FtwWiring, BitZeroFollowsNowValuesDespiteBuffer)
{
    WHEEL_FRAME_TIME = 0;
    Estimator est;
    est.frame_wheel_.push(100.0, 0, 0, 0, 0.9, 0.9);
    est.frame_wheel_.push(101.0, 0, 0, 0, 0.9, 0.9);
    est.last_wheel_speed_.store(0.01);
    for (int bit : {ftw::kBitGate, ftw::kBitSeedFlag})
        EXPECT_DOUBLE_EQ(est.wheelSpeedAt(100.5, bit), 0.01) << bit;
    est.z_anchor_wheel_moved_ft_ = true;
    est.z_anchor_wheel_moved_.store(false);
    EXPECT_FALSE(est.zAnchorWheelMoved()) << "비트 0 은 옛 깃발";
    EXPECT_EQ(est.ft_speed_miss_cnt_, 0);
    // 같은 버퍼에서 비트를 켜면 버퍼 값
    WHEEL_FRAME_TIME = ftw::kBitGate | ftw::kBitZAnchor;
    EXPECT_DOUBLE_EQ(est.wheelSpeedAt(100.5, ftw::kBitGate), 0.9);
    EXPECT_DOUBLE_EQ(est.wheelSpeedAt(100.5, ftw::kBitSeedFlag), 0.01) << "켜지 않은 비트는 지금 값";
    EXPECT_TRUE(est.zAnchorWheelMoved());
    // 거울 꼴·밀림 꼴의 비트 0 판(LaggedStop…·LaggedRealDrift…)도 반대 값 버퍼에서 지금 값을 따른 것이다
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    // 출력 처리기를 바꾸기 전에 로깅을 먼저 초기화한다 — 첫 RCLCPP 매크로의 자동 초기화가 처리기를 되돌리지 않게
    if (rcutils_logging_initialize() != RCUTILS_RET_OK)
        return 1;
    return RUN_ALL_TESTS();
}
