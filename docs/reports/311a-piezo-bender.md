# 311a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/piezo_bender.jl`: `piezo_bender_material` (데이터시트 역산), `PiezoBender`
  (상태 q, q̇, v; 내부 미지수 포트 힘·토크 4개와 전류).
- `case_registry_311a.jl`: 케이스 파일 type `piezo_bender`.
- `benchmarks/lib_electrical/piezo_bender_fixtures.jl`, `bench_piezo_bender.jl`: B1, B2.
- `packages/NuriNetwork/test/lib_electrical/piezo_bender.jl`.

## 테스트 결과

단위 시험 14개 통과. 기준해 상대 오차: DOPRI5 최대 1.9e-10, BDF 최대 1.6e-8. 작업 폴더 전체 1541개, 정리 규칙 10554개 통과. 데이터시트 기본값 역산이 문서 재료
기본값 (e₃₁ 7.5459, E 1.36628e11, ε 1.38965e-8)과 1e-4 안에서 맞는다.

## 명세와 다른 점

- 문서의 ε 역산 식은 C + 4 F_b y_f/V²이지만, 문서의 정방향 식 C = (ε + 12 e₃₁²/E) L w/d와 재료 기본값에 맞는 것은
  계수 4/3이다. 4/3을 썼다.
- 첫 고유 진동수 식의 상수 1.855는 외팔보 정확값 1.8751과 다르다. 문서 식대로 질량을 구하므로 유한 요소 첫 고유
  진동수는 f₀보다 2.2% 높다 (단위 시험에 적음).
- 관성을 끈 (준정적) 모델은 없다. 경계 조건은 포트 연결로 준다 (고정 = 병진·회전 포트를 접지).
- 전하·모멘트 부호는 문서의 데이터시트 식 (양 e₃₁ v → 양 끝 처짐, F_b와 y_f 부호 반대)과 에너지 보존에 맞췄다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 요소 3개, b_k 1e-5에서 BDF가 t = 0 실패 | atol 1e-14가 너무 작음 (높은 모드 감쇠가 빠름) | 시험은 atol 1e-12 | 해결 |

## 질문

없음
