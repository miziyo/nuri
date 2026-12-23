# 310u 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/programmable_sources.jl`: `ProgrammableVariation` (변화 값·미분·적분),
  `ProgrammableWaveform` (값과 해석 미분), 생성자 `ProgrammableVoltageSource`, `ProgrammableVoltageSourceThreePhase`.
- `case_registry_310u.jl`: 케이스 파일 type `programmable_voltage_source`, `programmable_voltage_source_three_phase`
  (케이스 키 = 생성자 키워드).
- `benchmarks/lib_electrical/programmable_source_fixtures.jl`, `bench_programmable_source.jl`: S1, S2, T1, T2.
- `packages/NuriNetwork/test/lib_electrical/programmable_sources.jl`.

## 테스트 결과

단위 시험 24개 통과. 작업 폴더 전체 1425개, 정리 규칙 10110개 통과. 기준해 상대 오차: DOPRI5 7.8e-10~3.8e-9, BDF 5.2e-10~1.1e-9.

## 명세와 다른 점

- 함수 꼴은 문서에 없어 Specialized Power Systems의 Programmable Voltage Source와 같게 둔다: 변화는 [시작, 정지)
  안에서만, 정지 뒤 처음 값으로 돌아간다. 변조는 시작 시각부터 sin(2π f_m (t − t₁)).
- 주파수 변화는 위상각 θ = 2π ∫ F dt로 적분해 파형이 끊기지 않는다.
- 고조파 크기는 바뀐 크기 M(t)에 비를 곱한다. 3상 고조파의 상순은 양 θ_k, 음 −θ_k, 영 0을 더한다.
- 3상 원천 임피던스의 R, L은 처음 크기·주파수로 계산한다.
- 외부 입력 (External) 방식, 잡음, 확장 (Expanded) 포트 선택지는 없다 (3상은 a, b, c, n 포트).

## 겪은 문제

없음

## 질문

없음
