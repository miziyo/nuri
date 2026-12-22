# 310w 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/transmission_line_three_phase.jl`: 조립 블록 `TransmissionLineThreePhase`
  (물리 값과 정상·영상 값, 구간 N개), 변환 함수 `transmission_line_sequence_to_physical`.
- `case_registry_310w.jl`: 케이스 파일 type `transmission_line_three_phase` (키는 생성자 키워드 이름).
- `benchmarks/lib_electrical/transmission_line_three_phase_fixtures.jl`, `bench_transmission_line_three_phase.jl`: P1, S1.
- `packages/NuriNetwork/test/lib_electrical/transmission_line_three_phase.jl`.

## 테스트 결과

단위 시험 30개 통과. 기준해 상대 오차: DOPRI5 3.8e-11 (P1), BDF 3.8e-8 (P1 b상 전류). 작업 폴더 전체
1467개, 정리 규칙 10213개 통과.

## 명세와 다른 점

- 가운데 마디의 대지 용량은 g1에 잇는다. 문서는 g1, g2를 끝마다 나눈다고만 쓴다 (보통 둘 다 접지라 결과는 같다).
- 고장 (fault) 선택지와 두 구간 (two-section) 모델 선택지는 없다.
- 포트는 펼친 꼴 (a1 … c2)만 된다. 복합 3상 포트는 회로망에 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| BDF가 t = 0에서 "step size too small" | 임피던스 없는 원천이 t = 0에 0 V 용량으로 직렬 기생 R만 통해 큰 전류를 흘림 | 시험 원천에 직렬 R·L을 둠 (실제 계통과 같음) | 해결 |

## 질문

없음
