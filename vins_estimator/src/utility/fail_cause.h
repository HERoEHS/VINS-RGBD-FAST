#pragma once

#include <string>

// [SW1-2155 E-6] 재부팅 원인 문구 — 순수 함수(헤더-only, gtest 대상)
//
// 배경: failureDetection 의 가드 갈래는 " guard escalation: prior amputation x<guard_escalation_max>
//   ..."(기본·4호기 3) 처럼 고정 문구만 찍어 STILL-DRIFT 로 일어난 재부팅도 '절제 N회'로 보였다.
//   가드 플래그를 세우는 곳에서 원인을 남기고, 재부팅 줄에 그 원인을 붙인다.
// ⚠️문구 제약(분석 도구가 글자로 센다):
//   - 'guard escalation' 은 남긴다(eval_kidnap.py 가 이 글자로 찾음).
//   - 'FAILURE'·'failure detection' 은 쓰지 않는다(analyze.py 가 재부팅 수로 셈).
//   - '[STILL-DRIFT]'·'[GAUGE-GUARD]' 처럼 대괄호 태그는 쓰지 않는다(가드 발동 수로 셈).
//   - STILL-DRIFT 재부팅 때 이 줄에 대괄호 없는 'STILL-DRIFT' 가 한 번 더 나온다 — 대괄호 없이 세는
//     옛 스크립트(sw1883/ab_run.sh:24)만 +1(GAUGE-GUARD 도 같은 이치).
namespace fail_cause
{

enum class GuardKind
{
    kGaugeNonrigid,  // GAUGE-GUARD 비강체 슬라이드 갈래의 절제
    kGaugePersist,   // GAUGE-GUARD 오염 지속(연속 solve) 갈래의 절제
    kStillDrift,     // STILL-DRIFT 정지 중 발산
};

// 두 GAUGE-GUARD 갈래는 연속 절제 수를 같이 세므로 '마지막 절제 갈래 + 연속 횟수'로 적는다.
inline std::string guardEscalationCause(GuardKind kind, int count)
{
    const std::string n = std::to_string(count);
    switch (kind)
    {
        case GuardKind::kGaugeNonrigid:
            return "GAUGE-GUARD 정화 없는 연속 절제 " + n + "회(마지막 절제: 비강체 슬라이드)";
        case GuardKind::kGaugePersist:
            return "GAUGE-GUARD 정화 없는 연속 절제 " + n + "회(마지막 절제: 오염 지속)";
        case GuardKind::kStillDrift:
            return "STILL-DRIFT 정지 확정 연속 " + n + "회";
    }
    return "알 수 없음";
}

// failureDetection 가드 갈래 한 줄(앞에 '[FAIL-CAUSE] ' 를 붙여 찍는다).
inline std::string guardEscalationLine(const std::string &cause)
{
    return "guard escalation — 원인: " + (cause.empty() ? std::string("알 수 없음") : cause);
}

}  // namespace fail_cause
