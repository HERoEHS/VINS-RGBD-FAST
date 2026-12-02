#pragma once
// [SW1-2155 고칠 방법 3] 프레임 시각 바퀴 값 — 바퀴 odom 을 헤더 시각과 함께 쌓아 두는 버퍼(ROS 비의존, gtest 대상).
//
// 왜: VINS 는 처리가 밀리면(11-30 최대 21.3 s) 몇 초 전 프레임을 지금 처리한다. 그런데 바퀴 값은 도착할 때마다
//   덮어쓰는 '지금' 값 하나뿐이라, 밀린 채 '직진 뒤 멈춤' 프레임을 처리하면 프레임은 주행인데 바퀴는 섰다고 보고
//   거짓 정지 경보·z 앵커 잘못 계승으로 재부팅했다(설계 bag/analysis/vins_reinit_20261130/fix_frame_wheel/DESIGN.md).
//   이 버퍼는 그 프레임·IMU 표본 '시각의' 바퀴 값을 꺼내 준다. 못 찾으면 kMiss 로 알려 호출측이 물러서거나 쉰다.
//
// 스레드: 바퀴 콜백 스레드가 넣고 뒷단 스레드가 읽는다 — 내부 mutex 하나만 쓰고, 그 안에서 다른 잠금을 잡지 않는다.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <mutex>

namespace frame_time_wheel
{

constexpr double kKeepSec     = 90.0;  // 보관 길이 — 11-30 최대 밀림 21.3 s 의 4배 여유
constexpr double kLinMovedMps = 0.05;  // z 앵커 '바퀴 병진 있음' 문턱 — inputWheel 의 옛 깃발 문턱과 같은 값

// 비트 스위치(yaml wheel_frame_time). 0 = 옛 동작.
constexpr int kBitStillAlarm = 1;  // 정지 경보(STILL-DRIFT 지속 정지 판정)
constexpr int kBitGate       = 2;  // 워밍업 게이트·Bg_z 잠금·[INIT-DIAG] 바퀴 칸
constexpr int kBitSeedFlag   = 4;  // 시드 다리 yaw 누적기의 '움직임' 깃발
constexpr int kBitZAnchor    = 8;  // z 앵커 계승 깃발

enum class Query
{
    kOk,    // 버퍼 범위 안
    kHold,  // 질의 시각이 마지막 표본보다 뒤 — 마지막 값(또는 있는 데까지)
    kMiss,  // 비었거나 질의 시각이 첫 표본보다 앞
};

struct Pose
{
    double x{0.0}, y{0.0};
    double yaw{0.0};  // unwrap 된 값 [rad] — 차를 빼면 ±π 를 넘는 회전도 그대로 나온다
};

class FrameTimeWheel
{
public:
    explicit FrameTimeWheel(double keep_s = kKeepSec) : keep_s_(keep_s) {}

    // 표본 하나. t 가 마지막보다 커야 받는다(같거나 작으면 버리고 센다). yaw 는 앞 표본에 이어 unwrap.
    //   speed = max(|v|,|ω|)(게이트·잠금·시드 깃발·진단), lin = |v|(z 앵커 — 제자리 회전은 병진이 아니다).
    bool push(double t, double x, double y, double yaw, double speed, double lin)
    {
        std::lock_guard<std::mutex> lk(m_);
        // 유한하지 않은 t 도 버린다 — 빈 버퍼에 NaN 이 첫 표본으로 들어가면 뒤 표본이 모두 버려진다
        if (!std::isfinite(t) || (!q_.empty() && !(t > q_.back().t)))
        {
            ++rejected_;
            return false;
        }
        // yaw 가 유한하지 않으면 그 표본만 NaN 으로 넣고, 이어 세기 기준(마지막 유한 원시값·unwrap 값)은 그대로 둔다.
        //   기준까지 NaN 이 되면 clear 전까지 모든 yaw 가 NaN 이 되어 비트 1 정지 경보가 소리 없이 영구히 꺼진다.
        double yu = std::numeric_limits<double>::quiet_NaN();
        if (std::isfinite(yaw))
        {
            yu = have_yaw_ ? last_yaw_u_ + std::remainder(yaw - last_raw_yaw_, 2.0 * M_PI)  // (−π, π] 로 감싼 증분
                           : yaw;
            last_raw_yaw_ = yaw;
            last_yaw_u_   = yu;
            have_yaw_     = true;
        }
        q_.push_back(Sample{t, x, y, yu, speed, lin});
        ever_ = true;
        while (q_.size() > 1 && q_.front().t < t - keep_s_)
            q_.pop_front();
        return true;
    }

    // 시계 역행 뒤 휠 기준 다시 잡기·WHEEL 틈 재시작 때. 추정기 clearState 에서는 부르지 않는다(바퀴 이력은
    //   추정기 바깥의 연속 기록). everPushed 는 지우지 않는다 — '바퀴 없는 설정' 가리기용이다.
    void clear()
    {
        std::lock_guard<std::mutex> lk(m_);
        q_.clear();
        have_yaw_ = false;  // unwrap 도 새 시간축의 첫 유한 yaw 부터 다시
    }

    bool everPushed() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return ever_;
    }
    std::size_t size() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return q_.size();
    }
    long rejected() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return rejected_;
    }
    // 마지막 표본 시각(비었으면 −1) — 로그의 '밀림'(마지막 바퀴 시각 − 프레임 바퀴 시각)용
    double lastT() const
    {
        std::lock_guard<std::mutex> lk(m_);
        return q_.empty() ? -1.0 : q_.back().t;
    }

    // 이웃 두 표본 사이 선형 보간(yaw 는 unwrap 값으로).
    //   첫 검사를 !(t >= 첫 표본) 꼴로 둔다 — t 가 NaN 이면 kMiss(아래 비교가 모두 거짓이 되어 q_[size] 를 읽지 않게).
    Query poseAt(double t, Pose *out) const
    {
        std::lock_guard<std::mutex> lk(m_);
        if (q_.empty() || !(t >= q_.front().t))
            return Query::kMiss;
        if (t >= q_.back().t)
        {
            *out = poseOf(q_.back());
            return t > q_.back().t ? Query::kHold : Query::kOk;
        }
        const std::size_t hi = upperIndex(t);  // q_[hi].t > t ≥ q_[hi-1].t
        const Sample &a = q_[hi - 1], &b = q_[hi];
        // 표본 시각과 딱 같으면 그 표본 값을 그대로 쓴다. 보간식은 0 × (이웃 NaN) = NaN 이라,
        //   이웃 표본 yaw 가 NaN 이면 멀쩡한 이 표본 값까지 NaN 이 된다(critic E2 시험). 유한 값이면 결과가 같다.
        if (t == a.t)
        {
            *out = poseOf(a);
            return Query::kOk;
        }
        const double  r = (t - a.t) / (b.t - a.t);
        out->x          = a.x + r * (b.x - a.x);
        out->y          = a.y + r * (b.y - a.y);
        out->yaw        = a.yaw_u + r * (b.yaw_u - a.yaw_u);
        return Query::kOk;
    }

    // t 이하 마지막 표본의 speed(0차 유지). NaN 이면 kMiss(poseAt 과 같은 꼴).
    Query speedAt(double t, double *out) const
    {
        std::lock_guard<std::mutex> lk(m_);
        if (q_.empty() || !(t >= q_.front().t))
            return Query::kMiss;
        if (t > q_.back().t)
        {
            *out = q_.back().speed;
            return Query::kHold;
        }
        *out = q_[upperIndex(t) - 1].speed;
        return Query::kOk;
    }

    // [a, b] 에서 0차 유지한 lin 의 최대 = 'a 이하 마지막 표본' + '(a, b] 안 표본들'. a 가 NaN 이면 kMiss.
    Query maxLinIn(double a, double b, double *out) const
    {
        std::lock_guard<std::mutex> lk(m_);
        if (q_.empty() || !(a >= q_.front().t))
            return Query::kMiss;
        std::size_t i = upperIndex(a) - 1;  // a 이하 마지막 표본
        double      m = q_[i].lin;
        for (++i; i < q_.size() && q_[i].t <= b; ++i)
            m = std::max(m, q_[i].lin);
        *out = m;
        return b > q_.back().t ? Query::kHold : Query::kOk;
    }

private:
    struct Sample
    {
        double t, x, y, yaw_u, speed, lin;
    };
    static Pose poseOf(const Sample &s) { return Pose{s.x, s.y, s.yaw_u}; }
    // t 보다 큰 첫 표본의 위치(없으면 size). 호출 전제: q_.front().t ≤ t → 결과 ≥ 1.
    std::size_t upperIndex(double t) const
    {
        const auto it = std::upper_bound(q_.begin(), q_.end(), t,
                                         [](double v, const Sample &s) { return v < s.t; });
        return static_cast<std::size_t>(it - q_.begin());
    }

    mutable std::mutex m_;
    std::deque<Sample> q_;
    double             keep_s_;
    double             last_raw_yaw_{0.0};  // 마지막 유한 원시 yaw
    double             last_yaw_u_{0.0};    // 그 표본의 unwrap 값
    bool               have_yaw_{false};    // 위 둘이 유효한가(clear 뒤 첫 유한 yaw 전엔 거짓)
    long               rejected_{0};
    bool               ever_{false};
};

// 바퀴 콜백의 넣기 순서 — 시계 역행 뒤 기준 다시 잡기(rebased)나 WHEEL 틈 재시작(gap_restart)이 있었으면
//   옛 이력을 지운 뒤 넣는다(그러지 않으면 새 시간축 표본이 옛 마지막 시각보다 작아 전부 버려진다).
//   지웠으면 true.
inline bool pushAfterGate(FrameTimeWheel &buf, bool rebased, bool gap_restart, double t, double x, double y,
                          double yaw, double speed, double lin)
{
    const bool cleared = rebased || gap_restart;
    if (cleared)
        buf.clear();
    buf.push(t, x, y, yaw, speed, lin);
    return cleared;
}

}  // namespace frame_time_wheel
