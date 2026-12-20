# 502a 회전 통로·회전 실린더 힘 (IL) 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/il_rotating.jl`에 RotatingChannelIL과 RotatingCylinderForceIL을 추가했다.
[회전 통로](https://www.mathworks.com/help/hydro/ref/rotatingchannelil.html)는 p_A에 ρ_A ω² r_B²/2를 더한 뒤 오리피스 식과 밀도 미분을 적용한다.
[회전 실린더 힘](https://www.mathworks.com/help/hydro/ref/rotatingcylinderforceil.html)은 포트 X에서 밀도를 얻고 R과 C에 서로 반대인 회전 추가력을 가한다. X에서 유량은 0이다.

## 테스트 결과

MATLAB R2026a에서 `simscape_lib_fluid_systems_rotating_il()`로 3 MPa와 3.1 MPa 두 저수조, 통로 단면적 1e-4 m², 반경 0.06 m, 각속도 400 sin(2πt) rad/s를 사용했다. 실린더 외경 반지름 0.1 m, 내경 반지름 0.05 m, 입구 반지름 0.06 m로 설정했다.
회로는 1초 동안 101개 시점을 기록한다. 회전 수두가 압력차를 넘으면 유량 방향이 바뀐다. 최대 속도에서 1.03861 kg/s, 4354.46 N이었다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 44/44 |
| TOML 회로와 Simscape 비교 | 106/106 |
| 유량 최대 오차 / 최대 절댓값 | 3.42e-15 |
| 힘 최대 오차 / 최대 절댓값 | 6.27e-16 |

허용치는 두 신호 모두 1e-8이다. 역회전 대칭, 힘의 반작용, 회전 수두와 압력차의 평형, 매개변수 범위, 중심 차분 야코비안도 검사했다. 대수식 부품이므로 격자 수렴 차수는 해당하지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/rotating_il.toml
julia --project=. benchmarks/lib_fluid_systems/bench_rotating_il.jl
```

## 명세와 다른 점

회전 작동기를 구성하는 보조 부품 두 개가 범위다. 강체 회전을 가정하고 유체 관성은 포함하지 않는다. 실린더의 정압 힘은 별도 기계 변환기가 맡는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 잘못된 물리 영역 연결과 유량 방향 | 블록 아이콘의 좌우 위치만으로 포트 순서를 정했다 | R2026a의 압력 기록으로 통로 A가 RConn1임을 확인했다. 실린더 X는 LConn3, C는 LConn2다 | 해결 |

## 질문

없음
