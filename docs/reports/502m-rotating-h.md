# 502m 구형 회전관과 회전 실린더의 원심력 보고서

## 구현한 것

`rotating_h.jl`에 [회전관](https://www.mathworks.com/help/hydro/ref/rotatingpipe.html)과 [회전 실린더 원심력](https://www.mathworks.com/help/hydro/ref/centrifugalforceinrotatingcylinder.html)을 추가했다. 각속도 ω에서 회전관 입구 압력을 ρ (r_B ω)²/2만큼 높인 뒤 오리피스 유량을 구한다. 환형 피스톤의 원심력은 `RotatingCylinderForceIL`의 기하식을 재사용하고 별도 밀도로 계산한다.

## 테스트 결과

`simscape_lib_fluid_systems_rotating_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 동일한 회전 신호를 두 블록에 보냈다. 20개 회로의 각 101시점에서 체적 유량·질량 유량·센서 반력을 확인했다. 양·음의 각속도, 정지, 역류와 유량 반전, 출구 압력과 유체 물성 변화, 양·음의 설치 방향을 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 압력 미분 | 160/160 |
| 밀집·희소 해법 Simscape 비교 | 300/300 |
| CLI 예제 | 1/1 |
| 참조 CSV 재생성 | 20개 SHA-256 일치 |

신호별 최대 절댓값으로 나눈 오차는 최대 8.23×10⁻¹¹ 미만이었다. 회전만 반대로 한 2번과 3번은 두 유량과 힘이 동일했다. 6번과 14번에서는 외부 압력차와 회전에 의한 수두가 서로 상쇄되면서 유량이 반전됐다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/rotating_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_rotating_h.jl
```

## 명세와 다른 점

R2026a 구형 회전관에서 임계 레이놀즈 수를 12, 140, 1500으로 바꿔도 10·17·18번의 원본 CSV는 동일했다. 19·20번은 출구 게이지 압력을 2 MPa에서 0.2 MPa로 바꾸어 다시 두 값을 확인했다. 최대 유량은 1.54149×10⁻⁷ m³/s에서 4.07069×10⁻⁷ m³/s로 바뀌었다. 이 범위에서 압력비 0.999의 전이식과 수치가 일치했다. `Re_cr`은 입력 호환을 위해 보존한다. 원심력은 유체 입구가 환형 피스톤의 안쪽 반경 이상이고 원심력이 양인 형상에 한한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 등압 회전 유량의 방향이 반대 | 회전관의 물리 포트 R1은 신호이며 축 쪽 A는 R2였다 | A, B를 R2, L1으로 명시하고 등압에서 회전 방향과 무관하게 바깥쪽으로 흐르는지 확인했다 | 해결 |

## 질문

없음
