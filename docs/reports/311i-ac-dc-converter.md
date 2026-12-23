# 311i 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/ac_dc_converter.jl`: `ACDCConverterThreePhase` (행동 모델, 상태
  [v_dx, v_qx, (P_AC), (V_DC)], 내부 미지수 I_DC).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311i.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/ac_dc_converter_fixtures.jl`, `bench_ac_dc_converter.jl`: 시험 모델 A1·A2와 닫힌 식 기준해.
- `packages/NuriNetwork/test/lib_electrical/ac_dc_converter.jl`: 포트·상태·시작값, 입력 검사, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 17개 통과. 기준해 상대 오차: DOPRI5 최대 1.0e-11 (A1), BDF 최대 2.5e-10 (A1). 작업 폴더 전체 시험 1688 통과, 정리 규칙 시험 11221 통과.

## 명세와 다른 점

- 최소 교류 전압과 기생 컨덕턴스 위치는 가정했다 (작업 명세). Simscape 비교가 필요하다.

## 겪은 문제

없음.

## 질문

- 교류 전압이 최소 전압 아래일 때 Simscape가 직류 출력을 어떻게 끄는지 확인이 필요하다.
