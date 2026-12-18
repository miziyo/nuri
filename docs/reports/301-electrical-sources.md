# 301 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/waveforms.jl`: `ConstantWaveform`, `SineWaveform`, `PulseWaveform`,
  `PiecewiseLinearWaveform`, `ExponentialWaveform`, `SFFMWaveform`, `SumWaveform`과 값, 시간 미분.
- `packages/NuriNetwork/src/lib_electrical/waveform_sources.jl`: `WaveformVoltageSource`, `WaveformCurrentSource`,
  `SupplyRail`과 블록별 생성 함수 18개.
- `packages/NuriNetwork/src/lib_electrical/case_registry_301.jl`: 케이스 파일 type 16개 등록 (SPICE 매개변수 이름).
- `benchmarks/lib_electrical/sources_fixtures.jl`, `bench_sources.jl`: 시험 모델 W1~W3.
- `packages/NuriNetwork/test/lib_electrical/sources.jl`: 파형 값, 시간 미분, 매개변수 검사, 등록.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): W1, W2 2.2e-16 (DOPRI5, BDF),
W3 5.0e-9 (DOPRI5), 9.8e-10 (BDF).

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| ee_lib 원본을 읽을 수 없다 | PC 설치 폴더의 블록 파일이 암호화된 `.sscp`다 | SPICE 3 정의와 문서 식으로 구현, Simscape 결과로 검증 | 받아들임 |
| 펄스의 꺾인 점을 풀이기가 건너뛸 수 있다 | 원천은 사건 함수를 쓰지 않는다 | 시험 모델은 꺾인 점을 기록 시각에 둔다. 짧은 펄스는 기록 간격을 줄여 쓴다 | 받아들임 |

## 질문

없음
