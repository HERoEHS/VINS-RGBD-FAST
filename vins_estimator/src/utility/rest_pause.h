#pragma once
// [SW1-2304] 충전 중 쉬는 동안 VINS 계산 멈추기 — 순수 판정 로직 (ROS·Eigen 미의존, 헤더 단독, gtest 대상)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.3.md §2
//
// 담는 것:
//   ① RestPauseDecider — rest/awake 신호 + 2 s 연속 조건으로 멈출지(§2.1)
//   ② RestPauseEntry   — 멈출 때 시드 재료가 있는지(§2.2-2)
//   ③ TrimOlderThan    — 쉬는 동안 IMU·바퀴 버퍼 앞쪽 자르기(§2.3)
//   ④ ImuStillWindow   — 쉬기에서 깬 세션의 문지기용 IMU 정지 창(§2.5)
#include <cmath>
#include <cstddef>
#include <deque>
#include <queue>
#include <utility>

namespace rest_pause
{

// ── ① 쉬기 판단 ────────────────────────────────────────────────────────────
// "rest" 이고 마지막 수신 나이 <= stale_s 가 hold_s 동안 연속이면 참.
// 그 밖(awake·모르는 글자·끊김·받은 적 없음)은 즉시 거짓이고 연속 기록도 0 으로 되돌린다.
class RestPauseDecider
{
  public:
    struct Params
    {
        double stale_s = 2.0;  // 마지막 rest 신호가 이보다 오래되면 끊김으로 본다
        double hold_s  = 2.0;  // 조건이 이만큼 연속으로 참이어야 멈춘다
    };

    void setParams(const Params &p) { p_ = p; }
    const Params &params() const { return p_; }

    // now_s: 단조 시계 [s]. last_is_rest: 마지막으로 받은 글자가 "rest" 인가.
    // has_last_recv=false 면 받은 적 없음. 반환값 = 지금 멈춰야 하는가.
    bool update(double now_s, bool last_is_rest, bool has_last_recv, double last_recv_s)
    {
        const bool signal_ok =
            last_is_rest && has_last_recv && (now_s - last_recv_s) <= p_.stale_s;
        if (!signal_ok)
        {
            // 끊김/받은 적 없음 = stale, awake/모르는 글자 = awake.
            exit_awake_ = !last_is_rest && has_last_recv;
            holding_    = false;
            want_       = false;
            return false;
        }
        if (!holding_)
        {
            holding_      = true;
            hold_start_s_ = now_s;
        }
        if (now_s - hold_start_s_ >= p_.hold_s)
            want_ = true;
        return want_;
    }

    bool wantPause() const { return want_; }
    // want_pause 가 거짓일 때의 까닭 — true 면 "awake"(awake/모르는 글자), false 면 "stale"(끊김·모름)
    bool lastExitWasAwake() const { return exit_awake_; }

    void reset()
    {
        holding_      = false;
        hold_start_s_ = 0.0;
        want_         = false;
        exit_awake_   = false;
    }

  private:
    Params p_;
    bool   holding_      = false;
    double hold_start_s_ = 0.0;
    bool   want_         = false;
    bool   exit_awake_   = false;
};

// ── ② 들어가기 판정 (시드 재료) ─────────────────────────────────────────────
// 반환 reason: "initial" | "no_seed" | "stale_seed" (허용이면 빈 문자열)
// 규칙: NON_LINEAR 아니면 initial; 시드 재료가 없으면 no_seed;
//       정화 pose 나이가 seed_max_age_s 를 넘고 앵커도 무효면 stale_seed.
struct EntryDecision
{
    bool        allowed;
    const char *reason;
};

struct EntryInput
{
    bool   nonlinear      = false;  // solver_flag == NON_LINEAR
    bool   seed_captured  = false;  // 시드 재료(정화 pose 또는 앵커)가 하나라도 있는가
    bool   has_clean_pose = false;  // clean_pose_t_ >= 0
    double clean_pose_age_s = 0.0;  // 현재 - clean_pose_t_ [s]
    bool   anchor_valid   = false;  // captureRebootSeed 의 앵커 분기 조건
    double seed_max_age_s = 60.0;
};

inline EntryDecision decideRestPauseEntry(const EntryInput &in)
{
    if (!in.nonlinear)
        return EntryDecision{false, "initial"};
    if (!in.seed_captured)
        return EntryDecision{false, "no_seed"};
    if (in.has_clean_pose && in.clean_pose_age_s > in.seed_max_age_s && !in.anchor_valid)
        return EntryDecision{false, "stale_seed"};
    if (!in.has_clean_pose && !in.anchor_valid)
        return EntryDecision{false, "no_seed"};
    return EntryDecision{true, ""};
}

inline EntryDecision decideRestPauseEntry(bool nonlinear, bool seed_captured, bool has_clean_pose,
                                          double clean_pose_age_s, bool anchor_valid,
                                          double seed_max_age_s)
{
    EntryInput in;
    in.nonlinear        = nonlinear;
    in.seed_captured    = seed_captured;
    in.has_clean_pose   = has_clean_pose;
    in.clean_pose_age_s = clean_pose_age_s;
    in.anchor_valid     = anchor_valid;
    in.seed_max_age_s   = seed_max_age_s;
    return decideRestPauseEntry(in);
}

// ── ③ 버퍼 앞쪽 자르기 ──────────────────────────────────────────────────────
// cutoff 보다 오래된(시각 < cutoff) 앞쪽 항목을 뺀다. 경계(==cutoff)는 남긴다.
template <typename T>
inline void TrimOlderThan(std::queue<std::pair<double, T>> &q, double cutoff)
{
    while (!q.empty() && q.front().first < cutoff)
        q.pop();
}

// ── ④ IMU 정지 창 ───────────────────────────────────────────────────────────
// 최근 window_s 안 표본의 가속도 노름 표준편차 < acc_std_max 이고
// 자이로 노름 최대 < gyr_max 이며, 표본이 창 전체를 덮을 때만 still()==true.
// 문턱 기본값은 scripts/eval/bias_separation.py GYR_MAX 0.05·ACC_STD 0.15 와 같다.
class ImuStillWindow
{
  public:
    struct Params
    {
        double window_s    = 0.5;
        double acc_std_max = 0.15;
        double gyr_max     = 0.05;
    };

    struct Sample
    {
        double t;
        double ax, ay, az;
        double gx, gy, gz;
    };

    void setParams(const Params &p) { p_ = p; }
    const Params &params() const { return p_; }

    void reset() { buf_.clear(); }

    void add(double t, double ax, double ay, double az, double gx, double gy, double gz)
    {
        buf_.push_back(Sample{t, ax, ay, az, gx, gy, gz});
        // 창을 덮는지 볼 경계 표본 하나(<= cutoff)를 남기고 더 오래된 것만 뺀다.
        const double cutoff = t - p_.window_s;
        while (buf_.size() > 1 && buf_[1].t <= cutoff)
            buf_.pop_front();
    }

    std::size_t size() const { return buf_.size(); }

    bool still() const
    {
        if (buf_.empty() || p_.window_s <= 0.0)
            return false;
        const double newest = buf_.back().t;
        const double cutoff = newest - p_.window_s;
        // 맨 앞 표본이 절단선보다 새것이면 창 전체를 아직 안 덮었다.
        if (buf_.front().t > cutoff + 1e-12)
            return false;

        double sum = 0.0, sum2 = 0.0, gmax = 0.0;
        int    n = 0;
        for (const Sample &s : buf_)
        {
            if (s.t < cutoff)
                continue;  // 경계 표본은 덮임 확인용일 뿐 통계에는 창 안 표본만
            const double an = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
            sum += an;
            sum2 += an * an;
            const double gn = std::sqrt(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
            if (gn > gmax)
                gmax = gn;
            ++n;
        }
        if (n <= 0)
            return false;
        const double mean = sum / n;
        double       var  = sum2 / n - mean * mean;
        if (var < 0.0)
            var = 0.0;
        const double acc_std = std::sqrt(var);
        return acc_std < p_.acc_std_max && gmax < p_.gyr_max;
    }

  private:
    Params             p_;
    std::deque<Sample> buf_;
};

}  // namespace rest_pause
