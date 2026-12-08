#pragma once
// [SW1-2155 E-4] 밀림 상한(lag cap) — VINS 뒷단이 밀리면 줄(feature_buf) 앞의 오래된 프레임을 건너뛰어 밀림을 묶는다.
//   순수 판정·줄 도우미·60 s 기록·줄 형식부(ROS 비의존 — gtest 가 가짜 줄로 시험한다).
//
// 배경: 트래커가 줄에 세운 프레임을 뒷단이 맨 앞부터 하나씩 처리한다. CPU 가 바쁘면 뒷단이 입력의 98.6 % 로만 처리해
//   몇 분 동안 밀림이 쌓인다(4호기 따라가기 5.7 s, 11-30 재초기화의 뿌리는 21 s). 줄엔 길이 제한도 버리기도 없다.
// 규칙: 꺼낸 프레임 f 의 '꺼낼 때 밀림' L_pop = 최신 IMU 시각 − (f 헤더 + td) 가 상한을 넘으면 f 를 건너뛰고 다음 프레임으로.
//   단 초기화 중·재시작 요청 중·줄에 더 새 프레임이 없음(가장 새 프레임은 늘 계산)·간격 지킴(처리 사진 사이 1.0 s 넘김)이면 처리한다.
//   건너뛴 프레임 구간의 IMU·바퀴 표본은 다음 처리 프레임 구간에 그대로 들어간다(getIMUInterval 은 지난 처리 시각 이하만 버림).
// 시각은 모두 센서 시각(헤더·IMU 도장) — 재생 배속과 무관하다. 기록은 스위치와 무관하게 늘 남는다(끄면 그림자 상한 1.0 s 로 셈만).
// 줄 머리 '[LAG-CAP] 60s'·'[LAG-CAP] 건너뛰기 시작'·'[LAG-CAP] 건너뛰기 끝'·'[LAG-CAP] 판단' 과 '키=값' 꼴은 분석 도구가 읽으니 바꾸지 않는다.
// L·cap 칸은 소수 6·3자리 — 3자리로 찍으면 건너뛴 L 1.0004 가 'skip_L_min=1.000 cap=1.00' 으로 보여 '건너뛴 L > cap' 검사가 헛 불합격한다.
// 문서: doc/LAG_CAP.md · 설계: bag/analysis/vins_reinit_20261130/fix_lag_cap/DESIGN.md

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace lag_cap
{

// 상한이 이보다 작으면 끔 — 평소 밀림(가운데 0.2~0.4 s)까지 건너뛰어 처리 사진이 크게 줄어든다.
constexpr double kMinCapS = 0.3;
// 끈 채(0)일 때 '건너뛸 후보 수'를 세는 그림자 상한 [s] — 추천 값과 같게 둔다. 켜면 밀림이 상한에서 멈춰 실제 건너뜀은
//   후보 수보다 훨씬 적다(흉내: 따라가기 후보 약 55 % vs 켰을 때 실제 2.6~2.8 %). 그러니 후보 수를 '켰을 때 건너뜀'으로 읽지 않는다.
constexpr double kShadowCapS = 1.0;
// 간격 지킴 [헤더 s]: 건너뛰면 처리 사진 사이가 이 값을 넘게 되면 건너뛰지 않는다.
//   까닭: 정지 판정은 두 처리 사진 사이 바퀴 평균 속도(< 0.02 m/s)로 하므로, 칸이 길수록 '서 있음'으로 잘못 묶일 때의 크기가 커진다
//   (0.02 m/s × 1 s = 2 cm·1.15°, 평소 칸 0.14 s 면 0.3 cm·0.16°). 트래커도 1.0 s 넘는 틈을 '끊긴 영상'으로 본다.
constexpr double kGapKeepS = 1.0;
// 늘 남기는 요약 줄의 창 길이 [센서 s] — [HF-LAG] 60s 와 같다.
constexpr double kWindowS = 60.0;
// 건너뛰기 구간 끝: 마지막 건너뜀 뒤 이만큼[센서 s] 건너뜀이 없으면 '끝' 줄 — 3 % 흩어진 건너뜀마다 줄이 나오지 않게.
constexpr double kRunEndQuietS = 5.0;
// 처리 시간 백분위(proc_p90)
constexpr double kProcPercentile = 0.9;

// 설정값 → 실제 상한. 0.3 미만(0·음수·NaN 포함)은 0 = 끔.
inline double effectiveCapS(double cfg) { return cfg >= kMinCapS ? cfg : 0.0; }
// 0 이 아닌데 끔으로 고쳐지는 값이면 시작 때 경고한다.
inline bool cfgNeedsWarn(double cfg) { return cfg != 0.0 && effectiveCapS(cfg) == 0.0; }

// 꺼낼 때 밀림 — E-2 의 L 과 같은 시계(헤더 + td 가 IMU 시계 위의 프레임 시각). 최신 IMU 가 없으면(NaN) NaN.
inline double lagPop(double latest_imu_t, double header_t, double td) { return latest_imu_t - (header_t + td); }

// 판단 사유 — 위에서부터 처음 맞는 것 하나. 사유가 하나뿐이라 60 s 줄에서 over_cap = keep_* 합이 늘 성립한다.
enum class Reason
{
    kOff,       // 1. 끔(상한 0)
    kUnderCap,  // 2. L_pop ≤ 상한, 또는 NaN(IMU 없음 → 늘 처리)
    kKeepInit,  // 3. 초기화 중(NON_LINEAR 아님) — init·[INIT-DIAG] 그대로
    kKeepReset, // 4. 재시작 요청 중 — 그 프레임은 다음 바퀴의 consumeResetRequest 가 정리한다(셈용 칸)
    kKeepLast,  // 5. 줄에 더 새 프레임이 없음 — 가장 새 프레임은 늘 계산(멈추지 않음)
    kKeepGap,   // 6. 간격 지킴 — 건너뛰면 처리 사진 사이가 kGapKeepS 를 넘음
    kSkip,      // 7. 건너뜀
};

inline const char *reasonName(Reason r)
{
    switch (r)
    {
    case Reason::kOff: return "off";
    case Reason::kUnderCap: return "under_cap";
    case Reason::kKeepInit: return "keep_init";
    case Reason::kKeepReset: return "keep_reset";
    case Reason::kKeepLast: return "keep_last";
    case Reason::kKeepGap: return "keep_gap";
    case Reason::kSkip: return "skip";
    }
    return "?";
}

// 상한을 넘었는데 처리하는 사유인가(over_cap 에 드는 넷)
inline bool isKeepOverCap(Reason r)
{
    return r == Reason::kKeepInit || r == Reason::kKeepReset || r == Reason::kKeepLast || r == Reason::kKeepGap;
}

// cap = 설정값(0.3 미만은 끔으로 고쳐 본다), next_minus_last = 줄의 다음 프레임 헤더 − 마지막 처리 프레임 헤더(td 뺌).
//   next_minus_last 가 NaN(마지막 처리 프레임 모름)이면 간격 지킴으로 본다 — 모를 땐 건너뛰지 않는 쪽이 안전하다.
inline Reason decide(double cap, double L_pop, bool nonlinear, bool resetting, bool newer_exists,
                     double next_minus_last)
{
    const double c = effectiveCapS(cap);
    if (c <= 0.0)
        return Reason::kOff;
    if (std::isnan(L_pop) || L_pop <= c)
        return Reason::kUnderCap;
    if (!nonlinear)
        return Reason::kKeepInit;
    if (resetting)
        return Reason::kKeepReset;
    if (!newer_exists)
        return Reason::kKeepLast;
    if (!(next_minus_last <= kGapKeepS))
        return Reason::kKeepGap;
    return Reason::kSkip;
}

// 실제 사유 + 기록용 사유. 끔이면 기록용은 그림자 상한 1.0 으로 다시 판단한 값(건너뛰지는 않음).
struct Decision
{
    Reason actual{Reason::kOff};
    Reason counted{Reason::kOff};
    double counted_cap{0.0};  // 기록용 사유를 낸 상한(켬 = 설정 상한, 끔 = kShadowCapS)
    bool   skip() const { return actual == Reason::kSkip; }
};

inline Decision decideWithShadow(double cap_cfg, double L_pop, bool nonlinear, bool resetting, bool newer_exists,
                                 double next_minus_last)
{
    Decision d;
    d.actual = decide(cap_cfg, L_pop, nonlinear, resetting, newer_exists, next_minus_last);
    if (d.actual == Reason::kOff)
    {
        d.counted     = decide(kShadowCapS, L_pop, nonlinear, resetting, newer_exists, next_minus_last);
        d.counted_cap = kShadowCapS;
    }
    else
    {
        d.counted     = d.actual;
        d.counted_cap = effectiveCapS(cap_cfg);
    }
    return d;
}

// 판단한 프레임 하나의 기록
struct FrameInfo
{
    double   t{0.0};                                       // 헤더 시각(td 뺌) — 60 s 창 시계
    double   L_pop{std::numeric_limits<double>::quiet_NaN()};
    long     q{0};                                         // 이 프레임을 꺼낼 때 줄 길이(이 프레임 포함)
    Decision d;
};

// 판단 때 한 번 읽는 문맥. 호출자는 m_backend 를 쥔 채 만든다(solver_flag 는 m_backend 아래에서만 바뀜).
struct TakeContext
{
    double cap_cfg{0.0};
    bool   nonlinear{false};
    bool   resetting{false};
    double last_processed_t{std::numeric_limits<double>::quiet_NaN()};  // 마지막 처리 프레임 헤더(td 뺌)
};

// 줄 도우미 — f(이미 꺼낸 프레임)를 판단하고, 건너뛰면 줄 맨 앞을 꺼내 f 에 넣고 되풀이한다. 처리할 프레임이 f 에 남는다.
//   엿보기와 꺼내기를 한 번에 하므로 호출자는 줄 잠금(m_feature)을 이 호출 내내 한 번만 쥔다 — 트래커가 엿본 뒤 줄을
//   비우는 엇갈림(영상 불연속 재시작)이 끼어들 수 없다. 줄이 비어 있으면 f 를 처리한다(kKeepLast).
//   header_of(프레임) → 헤더 시각, lag_of(헤더 시각) → L_pop, on_frame(FrameInfo) — 판단한 프레임마다(건너뛴 것 포함) 한 번.
//   돌려주는 값 = 건너뛴 수. kSkip 은 newer_exists 일 때만 나오므로 front() 는 늘 있다.
template <class Queue, class HeaderOf, class LagOf, class OnFrame>
long takeFreshest(Queue &q, typename Queue::value_type &f, long q_at_f, const TakeContext &ctx, HeaderOf header_of,
                  LagOf lag_of, OnFrame on_frame)
{
    long skipped = 0;
    long q_len   = q_at_f;
    while (true)
    {
        FrameInfo fi;
        fi.t     = header_of(f);
        fi.L_pop = lag_of(fi.t);
        fi.q     = q_len;
        const bool   newer = !q.empty();
        const double next_minus_last =
            newer ? header_of(q.front()) - ctx.last_processed_t : std::numeric_limits<double>::quiet_NaN();
        fi.d = decideWithShadow(ctx.cap_cfg, fi.L_pop, ctx.nonlinear, ctx.resetting, newer, next_minus_last);
        on_frame(fi);
        if (!fi.d.skip())
            return skipped;
        ++skipped;
        q_len = static_cast<long>(q.size());
        f     = std::move(q.front());
        q.pop();
    }
}

// 60 s 창 하나의 셈
struct WindowStats
{
    double t_end{0.0};
    double cap{0.0};          // 실제 상한(0 = 끔)
    long   in{0};             // 판단한 수(= done + skipped)
    long   done{0};           // 처리한 수
    long   skipped{0};        // 실제로 건너뛴 수(끄면 0)
    long   would_skip{0};     // 끔일 때 그림자 상한으로 kSkip 이었을 '후보' 수(켜면 줄에 '-') — 켰을 때 실제 건너뜀보다 훨씬 많다
    long   done_L_n{0};
    double done_L_max{0.0};   // 처리한 프레임만의 L_pop 최대
    long   skip_L_n{0};
    double skip_L_min{0.0};   // 건너뛴(끔이면 그림자 건너뜀) 프레임만의 L_pop 최소
    long   over_cap{0};       // L_pop > 상한(끔이면 1.0)인데 처리한 수 = keep_* 합
    long   keep_init{0}, keep_reset{0}, keep_last{0}, keep_gap{0};
    long   gap_n{0};
    double gap_max{0.0};      // 처리 사진 사이 헤더 간격 최대(NON_LINEAR 일 때 처리한 프레임만)
    long   proc_n{0};
    double proc_p90{0.0};     // m_backend 를 쥔 동안 벽시계 시간 p90 [s]
    long   q_max{0};          // 꺼낼 때 줄 길이 최대
};

// 건너뛰기 구간(시작·끝 줄)
struct RunEvent
{
    bool   started{false};
    double start_t{0.0};
    double start_L{0.0};
    long   start_q{0};
    bool   ended{false};
    double end_t{0.0};   // 그 구간 마지막 건너뜀의 헤더 시각
    double len_s{0.0};   // 마지막 − 처음 건너뜀 [센서 s]
    long   count{0};     // 그 구간 건너뛴 수
};

// 늘 켜 두는 감시. 뒷단 스레드 전용(잠금 없음).
class Monitor
{
  public:
    struct Output
    {
        bool        window_done{false};
        WindowStats window;
        RunEvent    run;
    };

    // 판단한 프레임마다(건너뛴 것 포함) 한 번. 창 경계는 이 프레임을 세기 '전'에 본다 — 끝난 창에 든 프레임의
    //   처리 시간(onProcessed)까지 그 창에 들어가게.
    Output onDecision(const FrameInfo &fi, double cap_cfg)
    {
        Output out;
        if (!std::isfinite(fi.t))
            return out;
        // 처음이거나 헤더 시각이 뒤로 갔으면(재생 되감기·재시작 뒤 시계 역행) 창을 새로 연다 — 버린 창은 찍지 않는다.
        if (!has_window_ || fi.t < win_start_ || (has_prev_ && fi.t < prev_t_))
        {
            has_window_ = true;
            win_start_  = fi.t;
            resetWindow();
        }
        else if (fi.t - win_start_ >= kWindowS)
        {
            out.window_done = true;
            out.window      = finishWindow(fi.t);
            win_start_      = fi.t;
            resetWindow();
        }
        has_prev_ = true;
        prev_t_   = fi.t;

        cur_.cap = effectiveCapS(cap_cfg);
        ++cur_.in;
        cur_.q_max = std::max(cur_.q_max, fi.q);
        const bool has_L = std::isfinite(fi.L_pop);
        if (fi.d.skip())
            ++cur_.skipped;
        else
        {
            ++cur_.done;
            if (has_L && (cur_.done_L_n++ == 0 || fi.L_pop > cur_.done_L_max))
                cur_.done_L_max = fi.L_pop;
        }
        if (fi.d.counted == Reason::kSkip)
        {
            if (fi.d.actual == Reason::kOff)
                ++cur_.would_skip;
            if (has_L && (cur_.skip_L_n++ == 0 || fi.L_pop < cur_.skip_L_min))
                cur_.skip_L_min = fi.L_pop;
        }
        if (isKeepOverCap(fi.d.counted))
        {
            ++cur_.over_cap;
            switch (fi.d.counted)
            {
            case Reason::kKeepInit: ++cur_.keep_init; break;
            case Reason::kKeepReset: ++cur_.keep_reset; break;
            case Reason::kKeepLast: ++cur_.keep_last; break;
            case Reason::kKeepGap: ++cur_.keep_gap; break;
            default: break;
            }
        }
        out.run = stepRun(fi);
        return out;
    }

    // 처리한 프레임 하나 — gap_s = 마지막 처리 프레임과의 헤더 간격(NaN = 세지 않음), proc_s = m_backend 쥔 시간 [s].
    void onProcessed(double gap_s, double proc_s)
    {
        if (!has_window_)
            return;
        if (std::isfinite(gap_s) && gap_s > 0.0 && (cur_.gap_n++ == 0 || gap_s > cur_.gap_max))
            cur_.gap_max = gap_s;
        if (std::isfinite(proc_s) && proc_s >= 0.0)
            proc_.push_back(proc_s);
    }

  private:
    void resetWindow()
    {
        cur_ = WindowStats{};
        proc_.clear();
    }

    WindowStats finishWindow(double t_end)
    {
        WindowStats w = cur_;
        w.t_end       = t_end;
        w.proc_n      = static_cast<long>(proc_.size());
        if (!proc_.empty())
        {
            // 가까운 순위(nearest-rank) p90 — 표본 n 개 중 ceil(0.9 n) 번째
            std::vector<double> s = proc_;
            std::sort(s.begin(), s.end());
            size_t k = static_cast<size_t>(std::ceil(kProcPercentile * static_cast<double>(s.size())));
            if (k < 1)
                k = 1;
            w.proc_p90 = s[k - 1];
        }
        return w;
    }

    RunEvent stepRun(const FrameInfo &fi)
    {
        RunEvent ev;
        // 마지막 건너뜀 뒤 kRunEndQuietS 동안 건너뜀이 없었거나 시각이 뒤로 갔으면 구간을 닫는다
        if (run_active_ && (fi.t < run_last_t_ || fi.t - run_last_t_ >= kRunEndQuietS))
        {
            ev.ended    = true;
            ev.end_t    = run_last_t_;
            ev.len_s    = run_last_t_ - run_start_t_;
            ev.count    = run_count_;
            run_active_ = false;
        }
        if (fi.d.skip())
        {
            if (!run_active_)
            {
                run_active_  = true;
                run_start_t_ = fi.t;
                run_count_   = 0;
                ev.started   = true;
                ev.start_t   = fi.t;
                ev.start_L   = fi.L_pop;
                ev.start_q   = fi.q;
            }
            ++run_count_;
            run_last_t_ = fi.t;
        }
        return ev;
    }

    bool                has_window_{false};
    double              win_start_{0.0};
    bool                has_prev_{false};
    double              prev_t_{0.0};
    WindowStats         cur_;
    std::vector<double> proc_;
    bool                run_active_{false};
    double              run_start_t_{0.0};
    double              run_last_t_{0.0};
    long                run_count_{0};
};

// ---- 줄 형식(gtest 가 글자를 고정한다) ----

inline std::string windowLine(const WindowStats &w)
{
    const bool enabled = w.cap > 0.0;
    char       would[32], done_L[32], skip_L[32], gap[32], proc[32], qmax[32];
    if (enabled)
        std::snprintf(would, sizeof(would), "-");
    else
        std::snprintf(would, sizeof(would), "%ld", w.would_skip);
    if (w.done_L_n > 0)
        std::snprintf(done_L, sizeof(done_L), "%.6f", w.done_L_max);
    else
        std::snprintf(done_L, sizeof(done_L), "-");
    if (w.skip_L_n > 0)
        std::snprintf(skip_L, sizeof(skip_L), "%.6f", w.skip_L_min);
    else
        std::snprintf(skip_L, sizeof(skip_L), "-");
    if (w.gap_n > 0)
        std::snprintf(gap, sizeof(gap), "%.3f", w.gap_max);
    else
        std::snprintf(gap, sizeof(gap), "-");
    if (w.proc_n > 0)
        std::snprintf(proc, sizeof(proc), "%.3f", w.proc_p90);
    else
        std::snprintf(proc, sizeof(proc), "-");
    if (w.in > 0)
        std::snprintf(qmax, sizeof(qmax), "%ld", w.q_max);
    else
        std::snprintf(qmax, sizeof(qmax), "-");

    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "[LAG-CAP] 60s t=%.3f cap=%.3f in=%ld done=%ld skipped=%ld would_skip=%s done_L_max=%s "
                  "skip_L_min=%s over_cap=%ld keep_init=%ld keep_reset=%ld keep_last=%ld keep_gap=%ld gap_max=%s "
                  "proc_p90=%s q_max=%s",
                  w.t_end, w.cap, w.in, w.done, w.skipped, would, done_L, skip_L, w.over_cap, w.keep_init,
                  w.keep_reset, w.keep_last, w.keep_gap, gap, proc, qmax);
    return buf;
}

inline std::string runStartLine(double t, double L_pop, long q)
{
    char buf[160];
    std::snprintf(buf, sizeof(buf), "[LAG-CAP] 건너뛰기 시작 t=%.3f L_pop=%.6f q=%ld", t, L_pop, q);
    return buf;
}

inline std::string runEndLine(double t, double len_s, long count)
{
    char buf[160];
    std::snprintf(buf, sizeof(buf), "[LAG-CAP] 건너뛰기 끝 t=%.3f 동안=%.2f 건너뜀=%ld", t, len_s, count);
    return buf;
}

// under_cap 이 아닌 판단 하나(DEBUG — 재생에서 --log-level vins_lag_cap:=debug 로 켬). 사유 = 기록용(끔이면 그림자 1.0 s),
//   실제 = 실제로 한 일(끔이면 off). 마지막 60 s 창·진행 중 구간이 끝 줄 없이 끊겨도 판단 하나하나는 남는다.
inline std::string decisionLine(const FrameInfo &fi)
{
    char buf[200];
    std::snprintf(buf, sizeof(buf), "[LAG-CAP] 판단 t=%.6f L_pop=%.6f 사유=%s q=%ld 실제=%s", fi.t, fi.L_pop,
                  reasonName(fi.d.counted), fi.q, reasonName(fi.d.actual));
    return buf;
}

// 판단 줄을 남길 판단인가 — 기록용 사유가 under_cap 이 아니면(켬·끔 그림자 모두). kOff 는 기록용 사유로 나오지 않는다.
inline bool logsDecision(const FrameInfo &fi) { return fi.d.counted != Reason::kUnderCap; }

}  // namespace lag_cap
