# 509a 등온·열액체·2상 물성 선택 보고서

## 구현한 것

[Isothermal Liquid Predefined Properties (IL)](https://www.mathworks.com/help/hydro/ref/isothermalliquidpredefinedpropertiesil.html), [Thermal Liquid Properties (TL)](https://www.mathworks.com/help/hydro/ref/thermalliquidpropertiestl.html), [Two-Phase Fluid Predefined Properties (2P)](https://www.mathworks.com/help/hydro/ref/twophasefluidpredefinedproperties2p.html)에서 물을 선택한 경우를 구현했다. 물의 상태량은 저장소의 공개 IAPWS-IF97 영역 1·2·4, 점도와 열전도도는 IAPWS 2008·2011 식으로 계산한다. 별도 물성 제공자가 없는 회로의 기존 기본 표는 유지했다.

등온·열액체의 온도 간격은 삼중점에서 임계점까지 30등분했다. 등온 액체는 기준 압력의 밀도, 체적 탄성 계수, 동점도와 10 MPa 상승 구간의 탄성 계수 할선 기울기로 압축과 공기 용해를 계산한다. 열액체는 대수 간격 압력 51개에서 액체 물성을 구한 뒤 기포를 더한다. 2상은 대수 간격 압력 121개, 정규화된 액체와 증기 에너지 각 65개를 쓴다. 각 블록은 연결망에 물성을 전달하며 출력 시점에 자신의 물성 포트에서 범위를 검사한다.

## 테스트 결과

`simscape_lib_fluid_systems_water_presets()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 물성 블록별 36회로, 총 108개 CSV를 만들었다. 각 파일의 0~1초 101시점에서 같은 절점의 저장조와 센서를 두 선형 풀이 방식으로 비교했다. 1~12번은 액체의 공기 0.5% 또는 2상 건도 0~1, 13~24번은 기포 없는 물 또는 과냉 액체, 25~36번은 공기 1%와 용해, 등온 점도 배율 1.25·폴리트로프 지수 1.4 또는 과열 증기다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 IF97 기준점·물성 항등식 | 1,243/1,243 |
| 물성 편차·센서 항등식·시간 불변성 | 6,000/6,000 |
| 명령줄 실행 | 3/3 |
| 재실행 CSV SHA-256 | 108/108 일치 |

| 물성 | R2026a 대비 최대 편차 | 상대 편차 기준 |
|---|---:|---:|
| 등온 밀도·체적 탄성 계수 | 0.00198%, 0.351% | 0.1%, 0.5% |
| 등온 동점도·점도 | 0.0384%, 0.0391% | 0.1% |
| 열액체 7개 출력 | 0.0883% 이하 | 0.1% |
| 2상 비체적·밀도 | 0.293%, 0.294% | 0.5% |
| 2상 점도·동점도·프란틀 수 | 0.463%, 0.473%, 0.610% | 1% |
| 2상 엔탈피·엔트로피·열전도도 | 0.0581% 이하 | 0.1% |
| 2상 포화 온도 | 0.0862 K | 절대 0.1 K |

2상 물성의 원본은 REFPROP 계열이며 각 표준과 표 격자에 따른 편차는 시간 적분 오차와 분리해 판단했다. 지정 온도는 절대 10⁻⁹ K, 정지 상태 시간 변동은 상대 10⁻¹² 이내다. 정온·정압 저장조의 정적 검증이므로 동적 기포·응축의 시간 응답을 검증한 결과로 해석하지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/isothermal_liquid_predefined_properties_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/thermal_liquid_properties_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/two_phase_fluid_predefined_properties_2p.toml
julia --project=. benchmarks/lib_fluid_systems/bench_water_presets.jl
```

## 명세와 다른 점

물만 제공한다. 등온·열액체는 273.16~473.15 K, 포화압 이상 22.064 MPa 이하로 한정했다. 2상은 1 kPa~15 MPa, 표의 비내부에너지 0~3.6 MJ/kg 범위에서 쓴다. 임계점 인근, 초임계, 조성 혼합물·기타 냉매는 제외한다. 출력 단계의 유효 범위 검사는 물성 블록이 연결된 절점에 한정된다. 네트워크 전체 절점 또는 뉴턴 반복 중간 상태를 보증하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 등온 물 95°C, 기준압 101325 Pa에서 R2026a가 물성 범위 오류로 중단했다. | R2026a에서 같은 온도와 회로 압력으로 기준압만 변경하면 실행됐다. 내부 판정 원인은 확인하지 못했다. | 12·24번에서 기준압을 200000 Pa로 명시했다. IF97 포화압으로 검사하는 Julia 쪽에 임의 보정은 두지 않았다. | 기준압 변경 검증 |
| 물성표 차이로 2상 프란틀 수가 최대 0.610% 달랐다. | 물성 기준식과 보간 격자가 다르다. | 센서의 시간 불변성과 질량·비체적·점도 항등식 및 공개 표준 검증점을 별도로 검사했다. | 편차 기록 |

## 질문

없음
