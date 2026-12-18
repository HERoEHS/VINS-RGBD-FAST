#pragma once
// [SW1-2304] 충전 중 쉬기(v0.5) — 쉬는 동안 저속 유지 판단 순수 로직 (ROS·Eigen 없음, 헤더 단독)
//   설계: ~/ros2_ws/bag/analysis/vins_rest_pause_20261217/DESIGN_v0.5.md
namespace rest_slow
{

// "rest" 이고 마지막 수신 나이 <= stale_s 가 hold_s 동안 연속이면 참.
// 그 밖(awake·모르는 글자·끊김·받은 적 없음)은 즉시 거짓이고 연속 기록도 0 으로 되돌린다.
class RestDecider
{
  public:
    struct Params
    {
        double stale_s = 2.0;  // 마지막 rest 신호가 이보다 오래되면 끊김으로 본다
        double hold_s  = 2.0;  // 조건이 이만큼 연속으로 참이어야 쉰다
    };

    void setParams(const Params &p) { p_ = p; }
    const Params &params() const { return p_; }

    // now_s: 단조 시계 [s]. last_is_rest: 마지막으로 받은 글자가 "rest" 인가.
    // has_last_recv=false 면 받은 적 없음. 반환값 = 지금 쉬어야 하는가.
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
    // want 가 거짓일 때의 까닭 — true 면 "awake"(awake/모르는 글자), false 면 "stale"(끊김·모름)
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

// 쉬는 동안(enable ∧ want ∧ 해 섬)에만 받기 상한을 slow_hz 로 낮춘다.
inline double RestSlowEffectiveHz(bool enable, bool want, bool nonlinear, double normal_hz,
                                  double slow_hz)
{
    return (enable && want && nonlinear) ? slow_hz : normal_hz;
}

}  // namespace rest_slow
