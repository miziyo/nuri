# 201 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/sinusoidal_sources.jl`: 사인 신호 `SinusoidalWave`와 사인 원천 4종.
- `packages/NuriNetwork/src/lib_driveline/noise_sources.jl`: 상태 없는 잡음 열 `NoiseSequence` (SplitMix64, Box–Muller)와 잡음 원천 4종.
- `packages/NuriNetwork/src/lib_driveline/power_sensors.jl`: 일률 센서 2종.
- `packages/NuriNetwork/test/lib_driveline/sources_sensors.jl`: 포트, 잡음 열의 재현성과 통계, 매개변수 검사.
- `benchmarks/lib_driveline/sources_sensors_fixtures.jl`, `bench_sources_sensors.jl`: 모델 P1~P8.

## 테스트 결과

`julia --project=. test/run_changed.jl origin/claude/project-thread-sdc3ys`: 통과.

기준해 상대 오차 (rtol 1e-10):

| 모델 | DOPRI5 | BDF |
|---|---|---|
| P1 사인 토크 | 1.9e-11 | 5.6e-9 |
| P2 사인 힘 | 2.9e-11 | 5.0e-9 |
| P3 사인 각속도 | 1.8e-10 | 9.9e-9 |
| P4 사인 속도 | 2.8e-10 | 2.2e-8 |
| P5 토크 잡음 (정규) | 1.1e-11 | 4.9e-10 |
| P6 힘 잡음 (균등) | 6.2e-11 | 2.2e-9 |
| P7 각속도 잡음 | 2.0e-12 | 7.2e-11 |
| P8 속도 잡음 | 9.8e-11 | 4.3e-9 |

Simscape 비교: CSV가 없어 건너뛰었다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 표본 경계와 기록 시각이 겹치면 일률 기록이 사건 앞 값인지 뒤 값인지 모호하다 | 마지막 기록 시각 t_end의 사건은 기록 전에 처리된다 | 경계가 기록 시각과 겹치지 않는 T_s를 골랐다 | 우회 |
| 기준해 풀이 시각에 거의 같은 두 점 (차 1e-17)이 생겨 DOPRI5 걸음이 너무 작아졌다 | 0.023 × 20과 0.46의 반올림 차 | 위와 같이 T_s를 바꿨다 | 해결 |
| MATLAB 잡음열과 값이 다르다 | 난수 생성기가 다르다 | 잡음 원천은 Simscape 비교에서 뺀다 (통계만 단위 시험) | 받아들임 |

## 질문

없음
