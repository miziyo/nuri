# 502o 구형 유압 단순 실린더의 행정과 비탄성 감쇠 보고서

## 구현한 것

`simple_cylinders_h.jl`에서 [단동](https://www.mathworks.com/help/hydro/ref/singleactinghydrauliccylindersimple.html)과 [복동](https://www.mathworks.com/help/hydro/ref/doubleactinghydrauliccylindersimple.html)의 유압·병진 포트를 잇는다. 초기 거리는 피스톤과 캡 사이의 양의 길이로 받는다. 방향을 ε, 상대 속도를 v라 하면 q_A = ε A_A v, q_B = −ε A_B v이고 단동은 A만 있다. 단동 변위 출력의 초기값은 ε x₀다.

## 테스트 결과

`simscape_lib_fluid_systems_simple_cylinders_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 형식의 16개 회로에 정지, 양방향 일정 속도, 정현파, 음의 게이지 압력, 서로 다른 면적과 역방향 설치를 넣었다. 각 101시점의 유량과 힘을 비교하고 단동은 변위 출력도 확인했다. 9~12번은 양쪽 끝단에 침투하고 15~16번은 역방향으로 침투한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 동력 수지 | 258/258 |
| 밀집·희소 해법 Simscape 비교 | 632/632 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 32개 SHA-256 일치 |

최대 상대 오차는 5.07×10⁻¹⁰ 미만이었다. 9·10번의 상대 속도는 ±0.08 m/s이고 마지막 침투 깊이는 0.04 m다. 감쇠 계수 2×10⁶ N·s/m²에서 반력은 ±6,400 N이었다. 11·12번은 침투했다가 돌아오며 후반 0.5초에는 반력이 사라졌다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_hydraulic_cylinder_simple.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_hydraulic_cylinder_simple.toml
julia --project=. benchmarks/lib_fluid_systems/bench_simple_cylinders_h.jl
```

## 명세와 다른 점

단순 실린더는 압축성·마찰·누설·피스톤 관성을 포함하지 않는다. 침투 방향과 상대 속도가 같은 경우에만 반력이 작용한다. 양쪽 끝단에서 소산 동력은 K_p |침투 깊이| v²이고 복귀할 때 0이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 역방향 단동의 초기화 거부 | 쿠션과 달리 초기 매개변수는 부호 있는 변위가 아니라 캡까지의 거리다 | 거리를 양수로 지정하고 역방향의 초기 출력 −0.04 m를 비교했다 | 해결 |

## 질문

없음
