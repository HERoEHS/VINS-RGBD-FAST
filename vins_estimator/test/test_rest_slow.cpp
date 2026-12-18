// [SW1-2304] 충전 중 쉬기(v0.5) 순수 로직 시험 — 헤더 단독(ROS·Eigen 없음)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.5.md
#include <gtest/gtest.h>

#include "../src/utility/frontend_rate_limiter.h"
#include "../src/utility/rest_slow.h"

using rest_slow::RestDecider;

// ── ① RestDecider (v0.4 시험 그대로) ───────────────────────────────────────
TEST(RestDecider, NeverReceivedIsFalse)
{
    RestDecider d;
    for (int i = 0; i < 50; ++i)
        EXPECT_FALSE(d.update(0.2 * i, false, false, 0.0));
    d.reset();
    EXPECT_FALSE(d.update(0.0, true, false, 0.0));
}

TEST(RestDecider, HoldTwoSecondsBeforeTrue)
{
    RestDecider d;
    // 0.25 s 마다 rest 수신(마지막 수신 시각 = 지금)
    for (int i = 0; i <= 8; ++i)
    {
        const double t = 0.25 * i;
        const bool   w = d.update(t, true, true, t);
        if (t < 2.0)
            EXPECT_FALSE(w) << "t=" << t;
        else
            EXPECT_TRUE(w) << "t=" << t;
    }
}

TEST(RestDecider, AwakeResetsImmediately)
{
    RestDecider d;
    for (int i = 0; i <= 10; ++i)
        d.update(0.25 * i, true, true, 0.25 * i);
    ASSERT_TRUE(d.wantPause());
    EXPECT_FALSE(d.update(3.0, false, true, 3.0));
    EXPECT_FALSE(d.wantPause());
    EXPECT_TRUE(d.lastExitWasAwake());
    // 다시 rest 여도 2 s 를 새로 채워야 한다
    EXPECT_FALSE(d.update(3.5, true, true, 3.5));
    EXPECT_FALSE(d.update(5.25, true, true, 5.25));
    EXPECT_TRUE(d.update(5.5, true, true, 5.5));
}

TEST(RestDecider, StaleSignalResetsImmediately)
{
    RestDecider d;
    for (int i = 0; i <= 10; ++i)
        d.update(0.25 * i, true, true, 0.25 * i);
    ASSERT_TRUE(d.wantPause());
    // 마지막 수신(2.5)에서 2 s 가 넘게 지나면 끊김
    EXPECT_FALSE(d.update(5.0, true, true, 2.5));
    EXPECT_FALSE(d.wantPause());
    EXPECT_FALSE(d.lastExitWasAwake());
    // 새 rest 가 오면 다시 2 s 연속부터
    EXPECT_FALSE(d.update(5.5, true, true, 5.5));
    EXPECT_FALSE(d.update(7.0, true, true, 7.0));
    EXPECT_TRUE(d.update(7.5, true, true, 7.5));
}

TEST(RestDecider, AlternatingRestAwakeNeverPauses)
{
    RestDecider d;
    for (int i = 0; i < 200; ++i)
    {
        const double t = 0.1 * i;
        const bool   w = d.update(t, (i % 2) == 0, true, t);
        EXPECT_FALSE(w) << "t=" << t;
    }
}

// ── ② 실효 주기 진리표 (8칸) ────────────────────────────────────────────────
TEST(RestSlowWanted, TruthTableWithGrace)
{
    using rest_slow::RestSlowWanted;
    EXPECT_TRUE(RestSlowWanted(true, true, true, 10.0, 5.0));
    EXPECT_FALSE(RestSlowWanted(false, true, true, 10.0, 5.0));  // 스위치 꺼짐
    EXPECT_FALSE(RestSlowWanted(true, false, true, 10.0, 5.0));  // 안 쉼
    EXPECT_FALSE(RestSlowWanted(true, true, false, 10.0, 5.0));  // 해 없음(INITIAL)
    EXPECT_FALSE(RestSlowWanted(true, true, true, 4.9, 5.0));    // 막 섰음 — 유예
    EXPECT_TRUE(RestSlowWanted(true, true, true, 5.0, 5.0));
}

// 15 Hz 영상에서 1.0 Hz 간격 문은 정확히 1 장/s(평균식 제한기는 1.5 장/s 였다)
TEST(SlowIntervalAdmit, OneHzFromFifteenHzIsOnePerSecond)
{
    double last = 0.0;
    int    admitted = 0;
    for (int i = 0; i < 150; ++i)  // 10 s
    {
        const double t = 100.0 + i / 15.0;
        if (rest_slow::SlowIntervalAdmit(t, last, 1.0))
        {
            last = t;
            ++admitted;
        }
    }
    EXPECT_GE(admitted, 10);
    EXPECT_LE(admitted, 11);
}

TEST(SlowIntervalAdmit, HalfHzAndEdges)
{
    double last = 0.0;
    int    admitted = 0;
    for (int i = 0; i < 300; ++i)  // 20 s
    {
        const double t = 100.0 + i / 15.0;
        if (rest_slow::SlowIntervalAdmit(t, last, 0.5))
        {
            last = t;
            ++admitted;
        }
    }
    EXPECT_GE(admitted, 10);
    EXPECT_LE(admitted, 11);
    EXPECT_TRUE(rest_slow::SlowIntervalAdmit(5.0, 0.0, 1.0));   // 처음
    EXPECT_TRUE(rest_slow::SlowIntervalAdmit(5.0, 9.0, 1.0));   // 시각 역행
    EXPECT_FALSE(rest_slow::SlowIntervalAdmit(9.5, 9.0, 1.0));  // 0.5 s 뿐
}

// 특징 0 개 장 뒤에 평균식 제한기를 다시 잡아도 간격 문은 영향을 받지 않는다(어두운 방 충전) — 간격 문은
//   제한기 상태를 안 보므로 마지막 받은 시각만 지키면 1 장/s 그대로.
TEST(SlowIntervalAdmit, IndependentOfRateLimiterRestart)
{
    FrontendRateLimiter lim;
    double last = 0.0;
    int    admitted = 0;
    lim.restart(100.0);
    for (int i = 1; i < 150; ++i)
    {
        const double t = 100.0 + i / 15.0;
        if (rest_slow::SlowIntervalAdmit(t, last, 1.0))
        {
            last = t;
            ++admitted;
            lim.restart(t);  // nodelet 의 특징 0 개 길 흉내
        }
    }
    EXPECT_LE(admitted, 11);
}

TEST(SanitizeRestSlowHz, RejectsNonPositiveAndTooHigh)
{
    bool fixed = false;
    EXPECT_DOUBLE_EQ(rest_slow::SanitizeRestSlowHz(1.0, 15.0, &fixed), 1.0);
    EXPECT_FALSE(fixed);
    EXPECT_DOUBLE_EQ(rest_slow::SanitizeRestSlowHz(0.5, 15.0, &fixed), 0.5);
    EXPECT_FALSE(fixed);
    EXPECT_DOUBLE_EQ(rest_slow::SanitizeRestSlowHz(0.0, 15.0, &fixed), 1.0);
    EXPECT_TRUE(fixed);
    EXPECT_DOUBLE_EQ(rest_slow::SanitizeRestSlowHz(-1.0, 15.0, &fixed), 1.0);
    EXPECT_TRUE(fixed);
    EXPECT_DOUBLE_EQ(rest_slow::SanitizeRestSlowHz(15.0, 15.0, &fixed), 1.0);
    EXPECT_TRUE(fixed);
}


// ── ③ 제한기 계약: 모드 바뀔 때 restart 가 왜 필요한지 ─────────────────────
namespace
{
int feed(FrontendRateLimiter &lim, double t0, double hz, int n, double max_hz)
{
    int admitted = 0;
    for (int i = 0; i < n; ++i)
        admitted += lim.admit(t0 + i / hz, max_hz) ? 1 : 0;
    return admitted;
}
}  // namespace

TEST(RestSlowRateLimiter, AverageLimiterAtOneHzActuallyAdmitsUpToOneAndHalfPerSecond)
{
    FrontendRateLimiter lim;
    lim.restart(100.0);
    const int admitted = feed(lim, 100.0, 15.0, 151, 1.0);  // 10 s
    // 반올림 비교(round(rate) > 1.0)라 1.5 장/s 미만까지 받는다 — 15 Hz(150 장)와 달리 대략 1 장/s 대.
    EXPECT_GE(admitted, 9);
    EXPECT_LE(admitted, 16);
}

TEST(RestSlowRateLimiter, RestartAtFifteenHzAdmitsImmediatelyAndKeepsUp)
{
    FrontendRateLimiter lim;
    lim.restart(100.0);
    const int n = 150;
    const int admitted = feed(lim, 100.0, 15.0, n, 15.0);
    EXPECT_EQ(admitted, n);
}

TEST(RestSlowRateLimiter, NoRestartOnOneToFifteenHzCausesBurst)
{
    // restart 없이 1 Hz → 15 Hz 로 바꾸면, 제한기가 "기준 이후 평균 장수/s" 로만 판단하므로
    //   평균이 15 Hz 로 오를 때까지 1 s 안에 거의 다 받아 몰림이 생긴다(그래서 restart 가 필요).
    FrontendRateLimiter lim;
    lim.restart(100.0);
    feed(lim, 100.0, 1.0, 11, 15.0);  // 0~10 s: 1 Hz 로 11 장(평균 1 장/s)
    const int burst = feed(lim, 110.0 + 1.0 / 15.0, 15.0, 15, 15.0);
    EXPECT_GE(burst, 13);

    // 대조: 15 Hz 시작 순간 restart 하면 1 s 동안 약 15 장(몰림 없음)
    FrontendRateLimiter fresh;
    fresh.restart(110.0);
    const int normal = feed(fresh, 110.0 + 1.0 / 15.0, 15.0, 15, 15.0);
    EXPECT_EQ(normal, 15);
}
