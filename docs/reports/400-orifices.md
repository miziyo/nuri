# 400 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_valves/valve_fluid.jl`: 부품의 유체 물성만 바꾸는 `replace_valve_fluid`.
- `.../valve_flow_paths.jl`: 여러 포트 밸브의 경로 흐름 `add_path_flow!`.
- `.../valve_opening.jl`: 매끈한 열림 비, 선형 면적, 활꼴·겹침 면적, 1D·2D 표 보간.
- `.../liquid_orifice_flow.jl`: IL·H 오리피스 압력-유량 식과 편미분.
- `.../isothermal_liquid_orifices.jl`: Orifice (IL), Spool Orifice (IL), Variable Overlapping Orifice (IL), Annular Leakage (IL).
- `.../hydraulic_orifices.jl`: Hydraulics 오리피스 9개.
- `packages/NuriNetwork/test/lib_fluid_valves/`: 도우미와 단위 시험 81개.
- `benchmarks/lib_fluid_valves/`: V1, V2 시험 모델, 독립 기준해, 벤치마크.
- `benchmarks/matlab/lib_fluid_valves_block_parameters.m`과 큐 한 줄: Simscape 매개변수 이름 CSV.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 아래 수치와 함께 통과 (PR 본문에 출력 요약).

독립 기준해와의 최대 상대 오차 (한계는 측정값의 약 4배):

| 모델 | 방법 | rtol 1e-6 | 1e-8 | 1e-10 |
|---|---|---|---|---|
| V1 | DOPRI5 | 2.7e-6 | 2.6e-8 | 6.3e-11 |
| V1 | BDF | 1.9e-6 | 2.3e-8 | 4.7e-10 |
| V1 | NDF | 7.0e-6 | 6.0e-8 | 6.1e-10 |
| V2 | DOPRI5 | 2.2e-7 | 9.8e-9 | 4.4e-10 |
| V2 | BDF | 2.2e-6 | 3.0e-8 | 3.0e-9 |
| V2 | NDF | 3.3e-6 | 3.8e-8 | 2.6e-9 |

Simscape 비교: CSV가 아직 없어 건너뛰었다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Fixed Orifice with Fluid Inertia에서 망 Newton이 t = 0에 수렴하지 않음 | 오리피스 압력 강하 p_o를 내부 미지수로 두고 q(p_o) = q를 풀었다. q ∝ √p_o 꼴은 Newton이 ±p_o를 오간다 | 역함수를 닫힌 꼴 p_o = sign(q) √((a + √(a² + 4a p_cr²))/2), a = (q/K)⁴로 써서 내부 미지수를 없앴다 | 해결 |
| 야코비안 차분 검사가 압력 0인 포트에서 실패 | 차분 간격이 1e-9 Pa라서 반올림 잡음이 컸다 | 간격을 max(|zᵢ|, max|z|)에 비례하게 했다 | 해결 |
| 식의 출처가 .ssc가 아님 | 클라우드에 .ssc가 아직 없다 | 문서 기억으로 쓰고 "확인 대기" 목록을 남겼다 | 결정 대기 |

## 질문

없음.
