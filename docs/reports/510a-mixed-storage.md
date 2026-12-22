# 510a 보고서 · 판형 응축기의 짧은 혼합물 과도

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/phase_exchange.jl`과 `phase_plate.jl`에 초기 구역 비율과 질량 민감도를 받는 선택형 `mixed_storage`를 추가했다. 기본 5상태 모드와 기존 단상 7상태 모드는 그대로다.
- `examples/lib_fluid_systems/plate_condenser_mixed.toml`은 초기 건도 0.35의 사용 예다. 양쪽 저장조는 같은 압력과 건도로 초기화하고 물은 293.15 K에서 출발한다. 형상 및 전도 저항은 [MathWorks 판형 응축기 설명](https://www.mathworks.com/help/hydro/ref/platecondenserevaporatortl2p.html)을 따른다. 아래 경계 근사는 이번에 만든 경험식이다.
- `packages/NuriNetwork/test/lib_fluid_systems/phase_plate.jl`에서 입력 정의역, 상태 수, 밀도 가중합, 질량 및 에너지 보존을 검사한다. `benchmarks/lib_fluid_systems/bench_phase_exchange.jl`에서 별도 실험으로 계수를 계산해 두 선형 풀이를 대조한다.
- `benchmarks/matlab/simscape_lib_fluid_systems_plate_start.m` 및 `simscape_lib_fluid_systems_plate_mixed.m`과 `benchmarks/data`의 해당 CSV 14개가 재현 자료다.

### 계산식과 적용 범위

압력은 Pa, 질량은 kg, 비내부에너지는 J/kg이다. 저장 체적 V는 (N+1)bWL/2이다. 연속 방정식으로 구한 ρ로 Δm=V(ρ−ρ₀)를 계산한다. 액체·증기 각각 zᵢ=zᵢ₀ exp(−βᵢ Δm), zₘ=1−zₗ−zᵥ다. 계수 βᵢ [kg⁻¹]는 별도 60 µs 실험의 −log(zᵢ,end/zᵢ,0)/Δm이다. 처음과 끝에 없는 구역은 0으로 둔다. 두 이웃 건도의 시작 비율과 계수를 각각 산술 평균한다. 입·출구가 포화 돔을 벗어나거나 혼합 구역이 소멸하면 계산을 중단한다.

구역 체적 가중 표 밀도 ρ*=zₗρₗ+zₘρₘ+zᵥρᵥ를 사용한다. 혼합물의 밀도와 액상 체적 비율 α는 3구역 관과 같은 비체적 적분으로 구한다. 밀도 편미분과 점도는 액체 가중치 zₗ+zₘα로 계산한다. 압력 방정식은 ρₚ dp/dt = Σṁ/V + (ρ−ρ*)/(1 s) − ρᵤ du출/dt 이다. 따라서 구역 질량을 바꾸더라도 총 질량은 포트 순유량으로만 변한다.

이 계수들은 101325 Pa, 기본 형상, 작은 동시 흡입의 첫 1 ms에서만 대조했다. 검증 조건의 과도 궤적은 계산 입력에 쓰지 않았다. 독립적인 구성식 유도, 관통 유동, 큰 질량 감소와 장기 운전은 미검증이다. 열량 오차가 작아도 구역별 질량이 같은 상대오차를 가진다고 볼 수 없다.

## 테스트 결과

저장소 루트에서 기존 Julia 검색 경로를 설정한다.

```powershell
julia --startup-file=no -O0 packages/NuriNetwork/test/lib_fluid_systems/phase_plate.jl
julia --startup-file=no -O0 benchmarks/lib_fluid_systems/bench_phase_exchange.jl
julia --startup-file=no -O0 bin/nuri.jl run examples/lib_fluid_systems/plate_condenser_mixed.toml
```

판형 단위 295건 중 신규 30건을 포함해 모두 통과했다. 기존 비교 664건, 추가 124건 통과. 10 µs 원본의 두 선형 풀이 비교는 각각 기준 초과로 남겼다. CLI 최종 양측 열량은 ±3224.10345074 W다. 조밀·희소 결과는 일치했다.

|검증 건도|계수 산출 건도|Simscape 간격|101시점 열량 최대 상대차|
|---|---|---|---|
|0.20|0.19, 0.21|1 µs|1.573×10⁻⁹ 미만|
|0.35|0.34, 0.36|1, 0.5, 0.25 µs|1.177×10⁻⁹ 미만|
|0.50|0.49, 0.51|1 µs|4.320×10⁻⁹ 미만|
|0.80|0.79, 0.81|1 µs|1.362×10⁻⁹ 미만|

재계측은 R2026a에서 아래와 같이 별도 폴더로 한다. 원본 10 µs는 기존 07_05.csv를 그대로 둔다.

```matlab
addpath('benchmarks/matlab')
out = tempname;
mkdir(out)
for x = [.19 .21 .34 .36 .49 .51 .79 .81]
    simscape_lib_fluid_systems_plate_start(out,x)
end
for x = [.20 .35 .50 .80]
    simscape_lib_fluid_systems_plate_mixed(out,x,10)
end
for n = [20 40]
    simscape_lib_fluid_systems_plate_mixed(out,.35,n)
end
```

## 명세와 다른 점

초기 계측이 필요해 원래 등가 관 동작과 구분했다. 허용오차와 기존 CSV는 바꾸지 않았다.

## 겪은 문제

|문제|원인|해결 방법|상태|
|---|---|---|---|
|초기 구역을 고정하면 건도 0.35 열량 오차가 5.24×10⁻⁷에 달함|전체 질량보다 구역 간 질량 이동이 훨씬 큼|이웃 건도의 로그 민감도로 경계 이동을 근사|우회|
|10 µs 원본에서 1.65303×10⁻⁷|원본과 0.25 µs의 Simscape 자체 차이도 1.65603×10⁻⁷|원본 미달을 별도로 검사하고 세분 자료를 병기|결정 대기|
|보조 초기 조건 탐색에서 400 K 물 저장조와 건도 0.01의 10 µs 적분이 실패|각각 물성 범위 초과 및 열용량률 미분값 비유한|기본 온도의 8개 별도 건도에서 0.5 µs로 계측. 실패한 두 탐색은 검증 범위 밖으로 기록|받아들임|

## 질문

없음
