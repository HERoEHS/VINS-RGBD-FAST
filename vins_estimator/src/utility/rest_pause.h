#pragma once
// [SW1-2304] 충전 중 쉬는 동안 VINS 계산 멈추기 — 순수 판정 로직 (ROS·Eigen 미의존, 헤더 단독, gtest 대상)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.4.md §2
//
// 담는 것:
//   ① RestPauseDecider — rest/awake 신호 + 2 s 연속 조건으로 멈출지(§2.1)
//   ② RestPauseEntry   — 멈출 때 시드 재료가 있는지(§2.2-2)
//   ③ TrimOlderThan    — 쉬는 동안 IMU·바퀴 버퍼 앞쪽 자르기(§2.3)
//   ④ ImuStillWindow   — 쉬기에서 깬 세션의 문지기용 IMU 정지 창(§2.5)
//   ⑤ LiftInfo         — 들림 토픽 JSON 읽기·엄격 시계 연장 판정(§2.5)
//   ⑥ RestFrameAction  — 트래커 프레임 처리 판정(§2.4)
//   ⑦ ShouldLogReject  — 거부 로그 스로틀(까닭이 바뀌면 바로)
#include <cmath>
#include <cstddef>
#include <deque>
#include <queue>
#include <string>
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
// 반환 reason: "seed_off" | "initial" | "no_seed" | "stale_seed" (허용이면 빈 문자열)
// 규칙: 시드 계승이 꺼져 있으면 seed_off; NON_LINEAR 아니면 initial;
//       시드 재료가 없으면 no_seed; 정화 pose 나이가 seed_max_age_s 를 넘고
//       앵커도 무효면 stale_seed.
struct EntryDecision
{
    bool        allowed;
    const char *reason;
};

struct EntryInput
{
    bool   seed_enabled   = true;   // USE_REBOOT_POSE_SEED
    bool   nonlinear      = false;  // solver_flag == NON_LINEAR
    bool   seed_captured  = false;  // 시드 재료(정화 pose 또는 앵커)가 하나라도 있는가
    bool   has_clean_pose = false;  // clean_pose_t_ >= 0
    double clean_pose_age_s = 0.0;  // 현재 - clean_pose_t_ [s]
    bool   anchor_valid   = false;  // captureRebootSeed 의 앵커 분기 조건
    double seed_max_age_s = 60.0;
};

inline EntryDecision decideRestPauseEntry(const EntryInput &in)
{
    if (!in.seed_enabled)
        return EntryDecision{false, "seed_off"};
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

inline EntryDecision decideRestPauseEntry(bool seed_enabled, bool nonlinear, bool seed_captured,
                                          bool has_clean_pose, double clean_pose_age_s,
                                          bool anchor_valid, double seed_max_age_s)
{
    EntryInput in;
    in.seed_enabled     = seed_enabled;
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
// 자이로 노름 최대 < gyr_max 이며, 표본이 창 전체를 덮고 min_samples 이상일 때만 still()==true.
// 문턱 기본값은 scripts/eval/bias_separation.py GYR_MAX 0.05·ACC_STD 0.15 와 같다.
class ImuStillWindow
{
  public:
    struct Params
    {
        double window_s    = 0.5;
        double acc_std_max = 0.15;
        double gyr_max     = 0.05;
        int    min_samples = 20;  // 창 안 표본이 이보다 적으면 경계 표본만으로 덮였다고 보지 않는다
        double max_gap_s   = 0.1;  // 표본 사이가 이보다 비면(끊김·시각 역행) 창을 비우고 새로 채운다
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
        // 공백 앞 옛 표본이 경계로 남으면 공백 뒤 몇 개만으로 "창을 덮었다"고 볼 수 있다 — 비우고 다시 센다.
        if (!buf_.empty() && (t < buf_.back().t || t - buf_.back().t > p_.max_gap_s))
            buf_.clear();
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
        if (n <= 0 || n < p_.min_samples)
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

// ── ⑤ 들림 정보 (엄격 모드 시계 연장) ───────────────────────────────────────
enum class LiftInfo
{
    kUnknown,
    kGrounded,
    kLifted,
    kSettling,
};

inline bool LiftJsonSpace(char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

// 들림 토픽 JSON 에서 "state" 따옴표 값을 읽는다. 못 찾거나 모르는 값이면 kUnknown. 예외 없음.
// [SW1-2304] 최상위 "judging" 이 false 면 판정을 믿지 않는다(도킹 lift_consumer 와 같은 fail-open).
//   키가 없는 옛 T3 는 지금처럼 state 만 읽는다.
inline LiftInfo LiftInfoFromJson(const std::string &s)
{
    const std::string jkey = "\"judging\"";
    const std::size_t jp   = s.find(jkey);
    if (jp != std::string::npos)
    {
        std::size_t q = jp + jkey.size();
        while (q < s.size() && LiftJsonSpace(s[q]))
            ++q;
        if (q < s.size() && s[q] == ':')
        {
            ++q;
            while (q < s.size() && LiftJsonSpace(s[q]))
                ++q;
            if (s.compare(q, 5, "false") == 0)
                return LiftInfo::kUnknown;
        }
    }
    const std::string key = "\"state\"";
    std::size_t       p   = s.find(key);
    if (p == std::string::npos)
        return LiftInfo::kUnknown;
    p += key.size();
    while (p < s.size() && LiftJsonSpace(s[p]))
        ++p;
    if (p >= s.size() || s[p] != ':')
        return LiftInfo::kUnknown;
    ++p;
    while (p < s.size() && LiftJsonSpace(s[p]))
        ++p;
    if (p >= s.size() || s[p] != '"')
        return LiftInfo::kUnknown;
    ++p;
    const std::size_t end = s.find('"', p);
    if (end == std::string::npos)
        return LiftInfo::kUnknown;
    const std::string v = s.substr(p, end - p);
    if (v == "GROUNDED")
        return LiftInfo::kGrounded;
    if (v == "LIFTED")
        return LiftInfo::kLifted;
    if (v == "SETTLING")
        return LiftInfo::kSettling;
    return LiftInfo::kUnknown;
}

// 받은 적 있고 나이 <= stale_s 이며 LIFTED/SETTLING 일 때만 참.
// 정보가 없으면(모름·끊김·받은 적 없음) 거짓 = 지금처럼 깬 뒤 wait_max 로 풀린다.
inline bool LiftHoldsStrict(LiftInfo info, bool has_recv, double age_s, double stale_s)
{
    if (!has_recv || !(age_s <= stale_s))
        return false;
    return info == LiftInfo::kLifted || info == LiftInfo::kSettling;
}

// ── ⑤-b 엄격 문지기 입력 판정 ─────────────────────────────────────────────────
// 신선한 들림 동안은 READY·FALLBACK 둘 다 보류한다(게이트에 imu_still=false 를 넘기고 시계도 미룬다).
// 깬 뒤 hold_max_s 를 넘긴 신선한 들림은 무시한다(T3 가 LIFTED 에 굳어도 무한 대기 방지).
struct StrictGateInput
{
    bool lift_hold;
    bool restart_clock;
    bool imu_still_for_gate;
    bool cap_reached;
};

inline StrictGateInput DecideStrictGateInput(bool strict_active, bool lift_fresh, double since_wake_s,
                                             double hold_max_s, bool imu_still)
{
    const bool cap_reached = strict_active && lift_fresh && (since_wake_s > hold_max_s);
    const bool lift_hold   = strict_active && lift_fresh && !cap_reached;
    return StrictGateInput{lift_hold, lift_hold, imu_still && !lift_hold, cap_reached};
}

// ── ⑥ 프레임 처리 판정 ───────────────────────────────────────────────────────
enum class RestFrameAction
{
    kNormal,
    kDrop,
    kWake,
    kTryEnter,
};

inline RestFrameAction DecideRestFrame(bool paused, bool want, bool entry_retry_ok)
{
    if (paused)
        return want ? RestFrameAction::kDrop : RestFrameAction::kWake;
    if (want && entry_retry_ok)
        return RestFrameAction::kTryEnter;
    return RestFrameAction::kNormal;
}

// ── ⑦ 거부 로그 스로틀 ───────────────────────────────────────────────────────
// 처음·까닭이 바뀌면 바로, 같은 까닭이면 60 s 에 한 번.
inline bool ShouldLogReject(const char *why, const std::string &last_why, double now_s,
                            double last_log_s)
{
    const std::string cur = (why != nullptr) ? why : "";
    if (last_log_s <= 0.0)
        return true;
    if (cur != last_why)
        return true;
    return (now_s - last_log_s) >= 60.0;
}

}  // namespace rest_pause
