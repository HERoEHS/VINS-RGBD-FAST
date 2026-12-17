// [SW1-1866] 워밍업 init 게이트 단위 테스트
// 계약 검증:
//   ① 정상 경로: 정지 실증(1단) → IMU 표본 축적(2단) → READY, 폴백 없음
//   ② 실증 중단 시 카운터 리셋(오염 창 폐기) — READY 지연
//   ③ 시작부터 주행(v13 무휴식 시작 재현) → 조기 폴백
//   ④ 간헐 움직임(조기 폴백 못 잡는 혼합 패턴) → 예산 폴백
//   ⑤ 폴백 후 정지 도래 → READY 전이(재정렬 기회) + fellBack() 유지
//   ⑥ reset() = 전 상태 초기화 (GUARD_RESET_PATH_CHECKLIST Q3)
//   ⑦ 비활성(still_samples<=0) = 항상 READY(기존 동작, 안전 기본)
#include <gtest/gtest.h>

#include <random>

#include "../src/utility/warmup_init_gate.h"

using warmup_init_gate::Gate;
using warmup_init_gate::Params;
using warmup_init_gate::Verdict;

namespace
{
// 테스트 공용 파라미터 — 실증 10샘플 + 축적 20샘플 + 조기 폴백 15샘플 + 예산 200샘플
Params testParams()
{
    Params p;
    p.still_samples  = 10;
    p.imu_samples    = 20;
    p.moving_samples = 15;
    p.budget_samples = 200;
    return p;
}

void feed(Gate &g, int n, bool wheel_still, bool leg_stable)
{
    for (int i = 0; i < n; ++i)
        g.onSample(wheel_still, leg_stable);
}
}  // namespace

// ① 정상 경로: 정지만 계속 → 실증(10) + 축적(20) = 30샘플째 READY
TEST(WarmupInitGate, StillPathReachesReady)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 29, true, true);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);   // 29샘플: 축적 19개 — 아직
    feed(g, 1, true, true);
    EXPECT_EQ(g.verdict(), Verdict::READY);  // 30샘플: 축적 20개 완료
    EXPECT_FALSE(g.fellBack());
}

// ② 축적 도중 다리가 움직이면 오염 창 폐기(둘 다 리셋) — 처음부터 다시 실증
TEST(WarmupInitGate, MotionDuringCollectionResetsBothCounters)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 25, true, true);                  // 실증 완료 + 축적 15개 진행 중
    feed(g, 1, true, false);                  // 다리 흔들림 1샘플 → 폐기
    EXPECT_EQ(g.imuCollected(), 0);
    EXPECT_EQ(g.stillStreak(), 0);
    feed(g, 29, true, true);                  // 리셋 후 29샘플 — 축적 19개
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
    feed(g, 1, true, true);
    EXPECT_EQ(g.verdict(), Verdict::READY);
}

// ③ 시작부터 주행(ⓑ v13 무휴식 시작) → 휠 주행 연속 실증 15샘플에서 조기 폴백
TEST(WarmupInitGate, DrivingFromStartEarlyFallback)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 14, false, true);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
    feed(g, 1, false, true);
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);  // 15샘플 연속 주행 = 상태 실증
    EXPECT_TRUE(g.fellBack());
}

// ③-b 주행 연속성이 끊기면 조기 폴백 스트릭도 리셋(간헐 정지는 '확실한 주행' 아님)
TEST(WarmupInitGate, IntermittentMotionDoesNotEarlyFallback)
{
    Gate g;
    g.setParams(testParams());
    for (int k = 0; k < 10; ++k)
    {
        feed(g, 14, false, true);  // 조기 폴백 문턱(15) 직전까지 주행
        feed(g, 1, true, true);    // 1샘플 정지 → 주행 스트릭 리셋
    }
    EXPECT_EQ(g.verdict(), Verdict::WAIT);  // 150샘플 — 예산(200) 전, 폴백 없음
}

// ④ 혼합 패턴(조기 폴백도 READY도 미달) → 예산 소진 시 폴백 = 무한 대기 금지 보장
TEST(WarmupInitGate, MixedPatternBudgetFallback)
{
    Gate g;
    g.setParams(testParams());
    // 정지 9샘플(실증 문턱 10 미달) + 주행 9샘플(조기 폴백 문턱 15 미달) 반복
    while (g.totalSamples() < 200 && g.verdict() == Verdict::WAIT)
    {
        feed(g, 9, true, true);
        feed(g, 9, false, true);
    }
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);
    EXPECT_TRUE(g.fellBack());
}

// ⑤ 폴백 후에도 관측 지속 → 정지 도래 시 READY 전이(재정렬 기회), fellBack()은 유지
TEST(WarmupInitGate, FallbackThenStillPromotesToReady)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 15, false, true);                    // 조기 폴백
    ASSERT_EQ(g.verdict(), Verdict::FALLBACK);
    feed(g, 30, true, true);                     // 정지 도래 — 실증 10 + 축적 20
    EXPECT_EQ(g.verdict(), Verdict::READY);
    EXPECT_TRUE(g.fellBack());                   // 잠정 init이었음은 계속 구분 가능
}

// ⑤-b 예산 소진 후에도 정지가 오면 READY 전이 가능(예산은 폴백 발동용이지 관측 중단이 아님)
TEST(WarmupInitGate, BudgetFallbackStillPromotesToReady)
{
    Gate g;
    g.setParams(testParams());
    while (g.verdict() == Verdict::WAIT)
    {
        feed(g, 9, true, true);
        feed(g, 9, false, true);
    }
    ASSERT_EQ(g.verdict(), Verdict::FALLBACK);
    feed(g, 30, true, true);
    EXPECT_EQ(g.verdict(), Verdict::READY);
}

// ⑥ reset() — 재초기화 경로에서 전 상태 초기화(Q3: 병리 중 리셋의 게이트 우회 차단)
TEST(WarmupInitGate, ResetClearsAllState)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 15, false, true);                    // 폴백 상태 도달
    ASSERT_TRUE(g.fellBack());
    g.reset();
    EXPECT_EQ(g.verdict(), Verdict::WAIT);       // 폴백·READY 흔적 소거
    EXPECT_FALSE(g.fellBack());
    EXPECT_EQ(g.totalSamples(), 0);
    feed(g, 30, true, true);                     // 리셋 후 정상 경로 재실증 가능
    EXPECT_EQ(g.verdict(), Verdict::READY);
}

// ⑥-b READY 도달 후 reset() → 다시 WAIT(재초기화 시 게이트 재가동)
TEST(WarmupInitGate, ResetAfterReadyRearms)
{
    Gate g;
    g.setParams(testParams());
    feed(g, 30, true, true);
    ASSERT_EQ(g.verdict(), Verdict::READY);
    g.reset();
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
}

// ⑦ 비활성(still_samples<=0) — 항상 READY = 기존 동작 보존(안전 기본)
TEST(WarmupInitGate, DisabledAlwaysReady)
{
    Gate g;
    Params p = testParams();
    p.still_samples = 0;
    g.setParams(p);
    EXPECT_EQ(g.verdict(), Verdict::READY);
    feed(g, 100, false, false);                  // 어떤 입력에도 게이트 개입 없음
    EXPECT_EQ(g.verdict(), Verdict::READY);
    EXPECT_FALSE(g.fellBack());
}

// ── [SW1-2304] 엄격 모드(쉬기에서 깬 세션) ───────────────────────────────────
// ⑧ 엄격 모드 꺼짐이면 imu_still=false 여도 예전 규칙 그대로(정지 표본 셈)
TEST(WarmupInitGate, StrictOffIgnoresImuStill)
{
    Gate g;
    g.setParams(testParams());
    for (int i = 0; i < 30; ++i)
        g.onSample(true, true, false, 0.01 * i);
    EXPECT_EQ(g.verdict(), Verdict::READY);
}

// ⑨ 엄격 모드에서 imu_still=false 면 정지 표본을 안 세고 실증이 리셋된다
TEST(WarmupInitGate, StrictHoldsStillCountersWhenImuNotStill)
{
    Gate g;
    g.setParams(testParams());
    g.setStrict(true, 0.0, 10.0);
    feed(g, 15, true, true);  // 실증 15 + 축적 5
    EXPECT_EQ(g.stillStreak(), 15);
    EXPECT_EQ(g.imuCollected(), 5);
    g.onSample(true, true, false, 0.1);
    EXPECT_EQ(g.stillStreak(), 0);
    EXPECT_EQ(g.imuCollected(), 0);
    // imu_still=false 만 계속되면 READY 에 못 간다
    for (int i = 0; i < 100; ++i)
        g.onSample(true, true, false, 0.2 + 0.01 * i);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
    // imu_still=true 면 다시 센다
    for (int i = 0; i < 30; ++i)
        g.onSample(true, true, true, 2.0 + 0.01 * i);
    EXPECT_EQ(g.verdict(), Verdict::READY);
}

// ⑩ 엄격 모드에서 imu_still=false 면 조기 폴백도 보류(주행 15표본 넘어도 WAIT)
TEST(WarmupInitGate, StrictHoldsEarlyFallbackWhenImuNotStill)
{
    Gate g;
    g.setParams(testParams());  // moving_samples=15
    g.setStrict(true, 0.0, 10.0);
    for (int i = 0; i < 50; ++i)
        g.onSample(false, true, false, 0.01 * i);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
    EXPECT_FALSE(g.fellBack());
    // imu 가 정지가 되는 순간 누적된 주행 실증으로 폴백이 발동한다
    g.onSample(false, true, true, 0.6);
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);
}

// ⑪ 엄격 모드에서 imu_still=false 면 예산 폴백도 보류, wait_max 지나면 원래 규칙
TEST(WarmupInitGate, StrictWaitMaxReleasesOriginalRules)
{
    Gate g;
    g.setParams(testParams());  // budget_samples=200
    g.setStrict(true, 0.0, 10.0);
    int i = 0;
    while (g.totalSamples() < 200)
    {
        // 정지 문턱(10) 미달 + 주행 문턱(15) 미달을 번갈아, imu_still 은 늘 false
        g.onSample(true, true, false, 0.01 * i);
        ++i;
        g.onSample(false, true, false, 0.01 * i);
        if (++i > 100000)
            break;
    }
    ASSERT_GE(g.totalSamples(), 200);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);  // 예산을 넘겨도 보류
    EXPECT_FALSE(g.fellBack());
    // wait_max(10 s) 를 넘으면 엄격 모드를 풀고 원래 규칙(예산 폴백)대로
    g.onSample(true, true, false, 10.5);
    EXPECT_FALSE(g.strictActive());
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);
}

// ⑫ 들린 동안 엄격 시계를 계속 다시 시작 — wait_max 를 넘어도 엄격 유지, 마지막 다시 시작 뒤 풀림
TEST(WarmupInitGate, StrictClockRestartExtendsWhileLifted)
{
    Gate g;
    g.setParams(testParams());  // still 10, imu 20, moving 15, budget 200
    g.setStrict(true, 0.0, 10.0);

    // 정지 바퀴·다리지만 IMU 흔들림 — 매 표본 시계를 다시 시작해 10 s 를 넘겨도 표본을 안 셈
    double t = 0.0;
    for (int i = 0; i < 120; ++i)  // 0 ~ 11.9 s
    {
        t = 0.1 * i;
        g.restartStrictClock(t);
        g.onSample(true, true, false, t);
    }
    EXPECT_TRUE(g.strictActive());
    EXPECT_EQ(g.stillStreak(), 0);
    EXPECT_EQ(g.imuCollected(), 0);
    EXPECT_EQ(g.verdict(), Verdict::WAIT);

    // 주행(휠 회전) 표본에도 조기 FALLBACK 은 보류된다 (moving 15 넘김, 예산 200 전)
    for (int i = 0; i < 60; ++i)
    {
        t = 12.0 + 0.1 * i;  // 12.0 ~ 17.9 s
        g.restartStrictClock(t);
        g.onSample(false, true, false, t);
    }
    EXPECT_TRUE(g.strictActive());
    EXPECT_FALSE(g.fellBack());
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
    EXPECT_LT(g.totalSamples(), 200);

    // 마지막 다시 시작(17.9) 뒤 wait_max(10 s) 가 지나면 엄격 해제 → 원래 규칙(조기 폴백)
    g.onSample(false, true, false, t + 10.01);
    EXPECT_FALSE(g.strictActive());
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);
}

// ⑬ 스위치 끔 동등성 — 엄격 모드를 안 켜면 옛 2인자와 새 4인자(imu_still·t 무작위)가 매 단계 같다
TEST(WarmupInitGate, StrictOffMatchesLegacyTwoArgRandomized)
{
    Gate legacy, current;
    legacy.setParams(testParams());
    current.setParams(testParams());
    std::mt19937                       rng(20261218u);
    std::uniform_int_distribution<int> bit(0, 1);
    double                             t = 0.0;
    for (int i = 0; i < 10000; ++i)
    {
        const bool wheel     = bit(rng) != 0;
        const bool leg       = bit(rng) != 0;
        const bool imu_still = bit(rng) != 0;
        t += 0.01;
        legacy.onSample(wheel, leg);
        current.onSample(wheel, leg, imu_still, t);
        ASSERT_EQ(current.verdict(), legacy.verdict()) << "i=" << i;
        ASSERT_EQ(current.stillStreak(), legacy.stillStreak()) << "i=" << i;
        ASSERT_EQ(current.imuCollected(), legacy.imuCollected()) << "i=" << i;
        ASSERT_EQ(current.totalSamples(), legacy.totalSamples()) << "i=" << i;
    }
    EXPECT_GT(legacy.totalSamples(), 0);
}

// ⑭ 엄격 + 매 표본 시계 다시 시작 + imu_still=false 로 예산(3000) 넘김 → 여전히 WAIT·FALLBACK 아님
TEST(WarmupInitGate, StrictLiftHoldPastBudgetStaysWait)
{
    Gate g;
    Params p;
    p.still_samples  = 10;
    p.imu_samples    = 20;
    p.moving_samples = 15;
    p.budget_samples = 3000;
    g.setParams(p);
    g.setStrict(true, 0.0, 10.0);
    double t = 0.0;
    for (int i = 0; i < 4200; ++i)  // 0.0026 s 간격 약 10.9 s — wait_max 와 예산 모두 넘김
    {
        t = 0.0026 * i;
        g.restartStrictClock(t);
        g.onSample(true, true, false, t);
    }
    EXPECT_GT(g.totalSamples(), 3000);
    EXPECT_GT(t, 10.0);
    EXPECT_TRUE(g.strictActive());
    EXPECT_FALSE(g.fellBack());
    EXPECT_EQ(g.verdict(), Verdict::WAIT);
}

// ⑮ 들림 끝(시계 다시 시작 멈춤·imu_still=true 정지 표본) 뒤 READY
TEST(WarmupInitGate, StrictLiftEndThenStillReachesReady)
{
    Gate g;
    Params p;
    p.still_samples  = 10;
    p.imu_samples    = 20;
    p.moving_samples = 15;
    p.budget_samples = 3000;
    g.setParams(p);
    g.setStrict(true, 0.0, 10.0);
    double t = 0.0;
    for (int i = 0; i < 250; ++i)  // 0.05 s 간격 12.5 s — wait_max 넘지만 매 표본 시계 다시 시작
    {
        t = 0.05 * i;
        g.restartStrictClock(t);
        g.onSample(true, true, false, t);
    }
    ASSERT_EQ(g.verdict(), Verdict::WAIT);
    ASSERT_TRUE(g.strictActive());
    for (int i = 0; i < 30; ++i)  // 들림 끝: 시계 다시 시작 없이 imu_still=true 정지 표본
    {
        t += 0.0026;
        g.onSample(true, true, true, t);
    }
    EXPECT_EQ(g.verdict(), Verdict::READY);
    EXPECT_FALSE(g.fellBack());
}

// ⑯ 들림 끝 뒤 imu_still=false 가 wait_max 넘게 이어지면 원래 규칙(FALLBACK 허용)
TEST(WarmupInitGate, StrictLiftEndThenNotStillReleasesToFallback)
{
    Gate g;
    g.setParams(testParams());  // budget_samples=200
    g.setStrict(true, 0.0, 10.0);
    double t = 0.0;
    for (int i = 0; i < 250; ++i)  // 예산 200 을 넘겨도 들림 보류 중에는 WAIT
    {
        t = 0.01 * i;
        g.restartStrictClock(t);
        g.onSample(true, true, false, t);
    }
    ASSERT_GT(g.totalSamples(), 200);
    ASSERT_TRUE(g.strictActive());
    ASSERT_EQ(g.verdict(), Verdict::WAIT);
    ASSERT_FALSE(g.fellBack());
    // 들림 끝: 시계 다시 시작을 멈추고 imu_still=false 가 wait_max(10 s) 를 넘으면 엄격 해제
    g.onSample(true, true, false, t + 10.01);
    EXPECT_FALSE(g.strictActive());
    EXPECT_EQ(g.verdict(), Verdict::FALLBACK);
    EXPECT_TRUE(g.fellBack());
}

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
