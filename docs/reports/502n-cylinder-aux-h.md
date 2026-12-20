# 502n 구형 유압 실린더의 마찰과 쿠션 보고서

## 구현한 것

`cylinder_aux_h.jl`의 [실린더 마찰](https://www.mathworks.com/help/hydro/ref/cylinderfriction.html)은 두 압력의 양수 부분만 마찰 하중에 쓴다. 상대 속도가 문턱값보다 작을 때에는 문턱에서의 마찰력을 원점까지 선형으로 잇는다. [실린더 쿠션](https://www.mathworks.com/help/hydro/ref/cylindercushion.html)은 세 병렬 경로의 유량을 합하고 A에 피스톤 체적 변화율 ε A v를 더한다. 로드에 작용하는 힘은 ε A p_A다. 간극 표는 SI 단위로 입력한다.

## 테스트 결과

`simscape_lib_fluid_systems_cylinder_aux_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 마찰 16개, 쿠션 20개 회로를 각 101시점에서 비교했다. 두 유압 포트의 체적 유량과 질량 유량, 로드 반력을 동시에 측정했다. 정지·정현파·문턱 속도·음의 게이지 압력, 체크 밸브의 닫힘·부분 열림·완전 열림, 반대 방향 설치와 사용자 면적 표를 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 수치 미분 | 439/439 |
| 밀집·희소 해법 Simscape 비교 | 792/792 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 36개 SHA-256 일치 |

최대 상대 오차는 1.40×10⁻¹⁰ 미만이었다. 영 신호의 최대 절대 오차는 10⁻¹² 미만이다. 압력과 속도에 대한 미분은 유한차분으로 대조했다. 쿠션의 유압·기계 동력 합은 (p_A − p_B) (−q_B)와 일치했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_friction_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cylinder_cushion_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_cylinder_aux_h.jl
```

## 명세와 다른 점

쿠션은 선형 보간·선형 외삽과 누설 하한을 구현했다. 매끄러운 보간과 끝값 유지 옵션은 제외했다. 구형 R2026a에서 세 경로의 천이 레이놀즈 수를 10에서 80~160으로 바꾼 회로까지 압력비 0.999를 공통으로 사용하는 식과 일치했다. 세 Re 값은 입력 호환을 위해 저장한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 역방향 쿠션의 초기화 실패 | 초기 피스톤 변위가 설치 방향과 반대였다 | 13~16번의 초기 위치를 −0.01 m로 바꾸고 생성자에서 부호를 검사한다 | 해결 |

## 질문

없음
