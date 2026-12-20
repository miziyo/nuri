# 502p 압축성 유압 실린더의 압력 변화와 초기 조건 보고서

## 구현한 것

`hydraulic_cylinders_h.jl`의 [단동](https://www.mathworks.com/help/hydro/ref/singleactinghydrauliccylinder.html)과 [복동](https://www.mathworks.com/help/hydro/ref/doubleactinghydrauliccylinder.html)은 기존 압축성 유압 변환기와 병진 끝단을 조립한다. 피스톤과 캡 사이의 거리 d, 행정 L에 대해 두 챔버의 시작 길이는 d와 L − d다. 유량은 압력에 따른 밀도비와 그 미분으로 피스톤 이동분과 유체 압축분을 함께 계산한다.

## 테스트 결과

`simscape_lib_fluid_systems_hydraulic_cylinders_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각각 20개 회로에서 저항 2×10⁹ 또는 3×10¹⁰ Pa·s/m³를 통해 압력을 걸었다. 초기 압력, 피스톤 면적, 끝단 강성·감쇠·전이 폭, 방향, 양 끝을 넘는 정현파, 공기 체적분율 0과 0.005를 대조했다. 101시점의 두 유량과 로드 반력을 측정하고 단동은 변위도 기록했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 압축성 유량 수지 | 284/284 |
| 밀집·희소 해법 Simscape 비교 | 736/736 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 40개 SHA-256 일치 |
| 공통 적분기 NuriODE | 2,360/2,360 |

영 신호의 절대 허용 오차는 10⁻¹²이고 다른 신호의 최대 상대 오차는 2.31×10⁻⁹ 미만이었다. 8번은 시작 거리 0.04 m에서 −0.04 m/s로 1초간 움직인다. 피스톤이 캡에 닿는 마지막 표본을 포함했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_hydraulic_cylinder.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_hydraulic_cylinder.toml
julia --project=. benchmarks/lib_fluid_systems/bench_hydraulic_cylinders_h.jl
```

## 명세와 다른 점

내부에서 변위를 적분하고 부드러운 접촉 모델을 쓴 경우를 검증했다. 외부 변위 입력과 다른 끝단 옵션은 제외했다. 8번은 공통 NuriODE의 종료 직전 사건 재시작 수정을 포함해야 한다. 이 수정은 유체 구현과 분리했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 8번 단동·복동에서 밀집·희소 모두 마지막 시각 직전에 중단 | 사건을 처리하고 남은 4~18 ulp가 적분기의 최소 걸음보다 짧았다 | 재시작 직후 남은 양의 간격에 도달하는 마지막 시도에만 실제 적분을 허용했다. 일반 시작의 최소 간격 오류를 유지하고 75개 집중 시험을 통과했다 | 별도 수정으로 해결 |

## 질문

없음
