# 503j 밸브판 오리피스 2종 보고서

## 구현한 것

`valve_plate.jl`에 [등온 액체용 밸브판](https://www.mathworks.com/help/hydro/ref/valveplateorificeil.html)과 [구형 유압 포팅 플레이트](https://www.mathworks.com/help/hydro/ref/portingplatevariableorifice.html)를 구현했다. 원형 구멍의 겹침 면적 r²(β − sin β)에 누설 면적을 더한다. IL은 개폐 경계를 매끄럽게 연결하고 구형에는 삼각형 전이 홈을 쓴다. 축 신호와 위상차는 rad, 유량은 IL에서 kg/s, 구형에서 m³/s이다.

## 테스트 결과

`simscape_lib_fluid_systems_valve_plate()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 유체별 14개, 총 28개 회로의 각 101시점에서 통과 유량을 비교했다. 개폐 경계, 위상차, 한 바퀴 전후, 피치·구멍 지름 변화, 4 Pa 차압, 정지, 역류와 미세 누설을 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 345/345 |
| 밀집·희소 해법 Simscape 비교 | 368/368 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 28개 SHA-256 일치 |

참조 신호의 최대 절댓값으로 나눈 최대 오차는 8.69×10⁻¹¹ 미만이었다. 영 차압은 절대 오차 10⁻¹² 미만을 검사했다. 구형의 질량 유량은 밀도와 체적 유량의 곱으로 따로 확인했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/valve_plate_orifice_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/porting_plate_variable_orifice_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_valve_plate.jl
```

## 명세와 다른 점

IL의 반각에는 asin(r/R), 구형에는 r/R을 썼다. 구형에서 전이 홈은 주 구멍이 완전히 열린 뒤 0.01 rad 동안 선형으로 닫혔다. 이 구간은 R2026a에서 확인한 호환 동작이다. 단일 구멍의 흐름만 검증했고 다기통 기계의 압력 맥동은 이 비교에 포함하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 회전각을 한 바퀴에서 잘라 내면 재개방되지 않음 | 한 바퀴를 넘긴 두 회로 모두 주기적인 재개방을 보였다 | 위상을 더한 각도에 2π 나머지 연산을 적용하고 두 유체의 재개방을 검사했다 | 해결 |

## 질문

없음
