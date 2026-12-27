# 305d 긴 PWM 전압열의 적분

2026-12-27 KST. [출력 시각 수정](305d-pwm-sampling.md) 이후 확인한 적분 누락을 고쳤다. 검증용 브랜치에 보관한다.

## 구현한 것

- `packages/NuriNetwork/src/network_block.jl`에서 실제 전환을 쓰는 ControlledPWMVoltage의 가장 짧은 주기를 T라 할 때, 가변 걸음을 T/2 이하로 제한했다. 평균 전압 모드는 제외한다. 사용자가 지정한 더 작은 최대 걸음을 유지한다.
- `packages/NuriSystem/src/simulate.jl`에서 이 제한을 DormandPrince, BDF, NDF에 적용한다. 사건이 다음 걸음에서 잡혀 출력과 한두 번의 반올림만큼 차이 날 때는 해당 표본을 기록하는 동안만 회로의 PWM 모드를 바꾸고 `finally`에서 돌려놓는다.
- `packages/NuriNetwork/src/lib_electrical/signal_ics.jl`에서 실제로 전환 경계에 있는지 확인한다. 0%, 100%, 지연 중, 평균 모드, 전환 간격이 시각 해상도에 가까운 경우를 따로 처리한다.
- `packages/NuriNetwork/test/lib_electrical/signal_ics.jl`에 전압 표본과 적분량을 각각 검사하는 회귀 시험을 추가했다. 같은 전압을 주기마다 한 번만 기록해도 누적량이 같아야 한다.

## 테스트 결과

윈도우 PC, Julia 1.13.3, 스레드 1개. `julia --startup-file=no`로 패키지 경로를 지정하고 아래 파일을 각각 독립된 시험 모듈에서 실행했다. 기존 기준과 오차는 그대로 썼다.

| 실행 파일 | 통과 |
|---|---:|
| test/cleanup.jl | 18,212 |
| packages/NuriNetwork/test/lib_electrical/signal_ics.jl | 258 |
| benchmarks/lib_electrical/bench_signal_ics.jl | 40 |
| packages/NuriODE/test/runtests.jl | 2,678 |
| packages/NuriSystem/test/runtests.jl | 94,814 |

전압원 5 V, 부하 1 kΩ, 듀티 일정, 한 주기에 표본 20개다. 정수 번호로 켜짐 구간을 구하고, 별도 적분기에서 구한 ∫V dt를 5 V × 총 켜짐 시간과 비교했다. 아래는 원인 분리 실험과 수정 후보의 수치다. 전압은 절대 차이 10⁻⁸ V, 적분은 상대 차이 10⁻¹⁰으로 판정했다.

| 조건 | 시험 수 | 전압이 다른 시험 | 다른 표본 / 전체 | 적분 최대 상대 차이 |
|---|---:|---:|---:|---:|
| 수정 전 자동 | 96 | 58 | 19,505 / 184,416 | 8.26 |
| 수정 전 최대 10T | 96 | 65 | 31,939 / 184,416 | 8.21 |
| 수정 전 최대 T/4 | 96 | 7 | 13 / 184,416 | 4.83×10⁻¹⁴ 미만 |
| 수정 후보, 세 설정 | 288 | 0 | 0 / 553,248 | 4.83×10⁻¹⁴ 미만 |
| 주기와 듀티를 바꾼 별도 조건 | 540 | 0 | 0 / 1,010,340 | 1.03×10⁻¹³ 미만 |

위 조합을 다시 확인하려면 305d 단위 시험을 불러온 모듈 안에서 다음을 실행한다. `check_pwm_area`는 세 적분법을 각각 실행하고 드문 출력에서도 적분을 추가로 비교한다.

```julia
for period_s in (1e-7, 1e-4, 0.1, 1.0), periods in (65, 127), shift in (0, 175)
    for high in (2, 11), maximum_ratio in (Inf, 10.0, 0.25)
        check_pwm_area(period_s, periods, shift, high, maximum_ratio)
    end
end
for period_s in (3.7e-6, 1/737, 0.013, 1/7, 1.3), periods in (56, 131), shift in (0, 7, 20)
    for high in (1, 6, 19), maximum_ratio in (Inf, 0.17)
        check_pwm_area(period_s, periods, shift, high, maximum_ratio)
    end
end
```

PC에서 Simscape 전기 예제 4개를 Nuri로 다시 풀었다. 81개 열의 차이 요약은 앞 백업과 같았다. 스테퍼 모터의 전압 4개 열은 맞고 HallEffectRotaryEncoderVoltage의 REV는 끝 시각 20초의 표본 한 곳이 다르다. IGBT 간략형의 변환은 별도 문제다.

## 명세와 다른 점

고정 걸음의 크기는 바꾸지 않았다. 이 실험은 일정한 듀티를 쓴다. 듀티가 급하게 변하거나 시각 해상도와 비슷하게 좁은 전환까지 정확함을 보이지는 않는다. 주기 신호의 사건 시각과 면적 시험이므로 공간 격자의 수렴 차수는 적용하지 않는다. 저장소 전체 시험과 벤치마크는 별도로 진행한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 긴 전압열에서 여러 펄스가 누락됐다 | 같은 감시 함수가 한 걸음 안에서 두 번 교차했다 | 주기의 절반으로 제한하고 누적 전압과 출력 표본 모두 확인했다 | 해결 |
| 최대 걸음을 줄여도 경계에서 전압이 달랐다 | 예를 들어 출력은 0.11 s, 전환은 0.11000000000000006 s였다. 아직 대기 사건이 없었다 | 모드 변경을 해당 표본 기록에만 적용했다 | 해결 |
| 모든 사건을 한 번의 반올림만큼 앞당기는 시험에서 적분이 멎었다 | 0.006499999999999999 s 부근에 더 작은 걸음을 요구했다 | 그 방법을 버리고 사건의 시각과 상태는 유지했다 | 해결 |
| 고정 걸음을 확인하는 새 시험의 RK4 가져오기가 실패했다 | NuriSystem의 이름을 NuriODE에서 읽었다 | 소속 패키지를 명시하고 처음부터 다시 실행했다 | 해결 |

## 질문

없음
