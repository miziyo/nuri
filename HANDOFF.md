# Nuri 1D 인수인계 · 2026-12-22

## 2026-12-23 · 여기서 시작

**최신 검증은 GitHub 복원본 기준이다.** 이 절과 바로 아래 온도별 실험을 우선하고, 과거 단계의 전체 검사와 미달 상태는 당시의 기록으로 읽는다. [3D 인계](https://github.com/miziyo/nuri/blob/codex/backup-3d-wallcht-20261222/HANDOFF.md)는 별도 브랜치 ec07c36이다. main은 변경하지 않았다.

### 실행과 결과

- [전체 시험](docs/handoff/1d/restored/fluid-all.log)에서 Windows Julia 1.13.3, 커밋 8c4089e의 패키지 156,651건, 명령행 32건, 정리·문서 검사 10,812건이 통과했다. `test/runtests.jl` 종료 코드 0을 확인했다. 내부에서 호출한 `benchmarks/run.jl` 종료 코드 0 및 수렴 차수 출력 검사가 통과했다. 벤치마크 소요 시간은 108분 20초다. 이 검사는 아래의 알려진 미달을 허용하므로 모든 Simscape 기준을 통과했다는 뜻은 아니다.
- [유체 단위](docs/handoff/1d/restored/pc-units.log) 33,380건 통과. [추가 11개](docs/handoff/1d/restored/pc-verify.log)는 단위 2,391건, 비교 1,926건 통과와 미달 6건이다. 기존 507a 미달 4건은 별도다. 검사들이 겹치므로 합산하지 않는다.
- 후속 691e3df까지 packages, benchmarks, test, examples의 변경은 없다. 별도로 해당 복원본에서 [온도별 보간 222건](docs/handoff/1d/restored/new-midpoint.log), [압축기 진단 89건](docs/handoff/1d/restored/new-isolate.log), [350 K CLI](docs/handoff/1d/restored/new-cli.log)를 재확인했다. 두 복원본의 유체 소스·시험·예제·벤치마크 394개 파일은 이 PC의 작업본과 줄바꿈을 제외하고 일치했다.

### 다음 작업 순서

1. **513a** [11개 운전점 중 44개 신호 비교](docs/handoff/1d/thermal/comparison.csv)에서 정지 영 신호 4개만 통과했다. [진단](docs/handoff/1d/thermal/isolate.csv)상 정격에서는 측정 압력을 넣으면 축동력 5개가 통과한다. 고정 고압·저압 가정을 풀고 밸브와 수액기 저장량을 연결한다. 변속 시 증발기 출구 비엔탈피와 초기 열량도 분리한다. 네 출력군이 자동 비교에서 미달이다.
2. **510a** [선택형 구역 모델](docs/reports/510a-mixed-storage.md)은 아래 세 간격 보간으로 초기 건도 0.35에서 초기 질량과 1 ms 열량을 확인했다. 계측 의존성을 줄이고 온도별 장기 거동과 구역별 질량을 확인한다. 원본 10 µs 열량은 조밀·희소 두 풀이에서 미달이다. 습공기 원본 2·4번도 추적한다.
3. **512a·507a** 원본과 정밀 재계산을 구분한다. 고유량 10·14·16·20·22번과 원본 58·59번의 미달을 보존한다. 기준값·허용오차를 바꾸지 않는다.

저장소 루트에서 실행한다. 아래 명령은 각각 별도 Julia 프로세스를 사용한다.

```powershell
$env:JULIA_DEPOT_PATH = "$PWD\.codex-depot;"
$env:JULIA_LOAD_PATH = ((Get-ChildItem packages -Directory | ForEach-Object FullName) -join ';') + ';@stdlib'
$env:JULIA_NUM_THREADS = 1
$env:OPENBLAS_NUM_THREADS = 1
julia --startup-file=no -O0 docs/handoff/1d/thermal/isolate.jl isolate-new.csv
julia --startup-file=no -O0 docs/handoff/1d/water/midpoint.jl
julia --startup-file=no -O0 docs/handoff/1d/verify.jl
julia --startup-file=no -O0 test/runtests.jl
```

각 검증이 끝날 때마다 새 결과와 남은 오차·재현법을 위에 추가하고 분야별 백업 브랜치의 원격 커밋을 확인한다. 병합은 사용자가 결정한다.

## 510a 초기 냉매 질량과 열량 · 세 건도 간격의 보간

[재현 코드](docs/handoff/1d/water/midpoint.jl) · [222건 통과 로그](docs/handoff/1d/water/estimate-final.log) · [350 K 실행 예제](docs/handoff/1d/water/plate_350.toml) · [명령행 결과](docs/handoff/1d/water/water-cli.log)

280·293.15·320·350 K, 101325 Pa에서 건도 0.35를 검증했다. 같은 온도의 건도 0.35±h, h=0.01, 0.005, 0.0025에서 R2026a의 60 µs 자료를 따로 계측했다. 초기 액체 비율과 질량 민감도 각각의 양쪽 평균을 A(h)로 놓는다. (64 A(h/4) − 20 A(h/2) + A(h))/45로 짝수 차수 오차의 처음 두 항을 제거했다. 초기 액체 비율의 대칭 평균에서 관측한 수렴 차수는 2.0011 부근이었다.

계수를 고른 뒤 건도 0.35의 실측값과 비교했다. 4개 온도에서 초기 질량 최대 상대차 3.338×10⁻¹² 미만, 9개 세분 기준의 1 ms 열량 최대 상대차 1.135×10⁻⁹ 미만이다. 열량은 101시점에서 대조했다. 조밀·희소 풀이와 동봉한 TOML 4개도 대조했다. **이 초기화는 같은 온도에서 6개의 주변 건도를 계측해야 한다.** 임의의 냉매·압력·운전 시간이나 시간별 구역 질량 정확도에 대한 검증은 아니다. 이전의 고정 계수·두 점 예제와 원본 10 µs 미달을 유지했다.

저장소 루트에서 다음을 실행한다. 293.15 K의 h=0.01 자료와 기준 시계열은 benchmarks/data에서, 나머지는 아래 코드와 같은 폴더에서 읽는다.

```powershell
julia --startup-file=no -O0 docs/handoff/1d/water/midpoint.jl
julia --startup-file=no -O0 bin/nuri.jl run docs/handoff/1d/water/plate_350.toml
```

재계측할 경우 R2026a에서 아래 명령을 사용한다. 새 폴더를 사용해 기존 자료를 보존한다. 293.15 K의 h=0.01 및 검증 자료는 [기존 계측 안내](docs/reports/510a-mixed-storage.md)를 따른다.

```matlab
addpath('benchmarks/matlab','docs/handoff/1d/water')
out = tempname;
mkdir(out)
for t = [280 320 350]
    for x = [.34 .36]
        water_start(out,x,t)
    end
    for x = [.345 .355 .3475 .3525]
        water_midpoint(out,x,t)
    end
    for n = [10 20]
        plate_temperature(out,t,n)
    end
end
for x = [.345 .355 .3475 .3525]
    nominal_start(out,x)
end
```

## 510a 온도별 초기 계측과 1D 복원 확인

[온도별 계산](docs/handoff/1d/water/water_local.jl) · [결과 81건](docs/handoff/1d/water/water_local.log) · [복원 로그](docs/handoff/1d/restored/pc-verify.log)

350 K에서 초기 질량 차이는 7.64%에서 0.03269%로 감소했다. 280·320 K에서는 0.02761%, 0.03103% 이하다. 3개 온도 모두 초기 건도 0.34와 0.36의 60 µs 계측으로 건도 0.35의 1 ms 시험을 예측했다. 두 적분 간격의 열량 최대 상대차는 1.549×10⁻⁹ 미만이다. **초기 질량은 아직 10⁻⁷ 미달이다.** 실험값이 없는 온도에 그대로 적용하지 않는다.

저장소 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/water/water_local.jl`을 실행한다. MATLAB은 같은 경로의 `water_start(out,x,t)`를 x=0.34와 0.36 및 t=280, 320, 350 K에서 실행한다. 과거 고정 계수 시험은 아래에 보존했다.

8c4089e 복원본 유체 관련 394개 파일이 PC와 일치했다. [유체 단위 33,380건](docs/handoff/1d/restored/pc-units.log) 통과. 신규 11개 단위 2,391건, 비교 1,926건 통과, 판형 2건과 냉동 4개 신호군 미달이다. 별도 507a 비교는 1,384건 통과와 기존 미달 4건이다. [압축기 대조](docs/handoff/1d/restored/pc-compare.log), [구역 분리](docs/handoff/1d/restored/pc-zones.log), [CLI](docs/handoff/1d/restored/pc-cli.log)도 실행했다. 아래 과거 전체 검사 수치는 현재 복원본과 구분한다.

## 510a 물 온도 교차 검증 · 저장 질량 주의

[실행 로그](docs/handoff/1d/water/holdout2.log) · [추가 MATLAB 자료](docs/handoff/1d/water)

건도 0.35와 293.15 K에서 쓰던 예제의 계수를 고정하고, 물의 초기 온도와 두 저장조를 280·320·350 K로 바꿨다. 이 PC에서 Simscape R2026a를 1 µs와 0.5 µs로 적분해 6개 자료를 새로 만들었다. 1 ms 열량 최대 상대차는 5.637×10⁻⁸ 미만이다. **초기 냉매 질량은 각각 2.86%, 4.19%, 7.64% 차이가 난다.** 45건 검사는 온도·시각·양측 열수지·열량 및 질량 오차의 유한성을 확인한다. 질량 정확도에 합격한 것이 아니다. 고정 계수로 다른 온도의 충전량을 정하지 않는다.

저장소 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/water/temperature.jl`을 실행한다. MATLAB은 `addpath('benchmarks/matlab','docs/handoff/1d/water')` 후 별도 폴더에서 온도별로 `plate_temperature(out,t,10)`과 `plate_temperature(out,t,20)`을 실행한다. 다음에는 온도 변화에 따른 초기 구역 비율을 따로 대조한다.

## 513a 진단 · 압력과 흡입 비엔탈피의 영향

[비교표](docs/handoff/1d/thermal/isolate.csv) · [재현 코드](docs/handoff/1d/thermal/isolate.jl) · [89건 통과 로그](docs/handoff/1d/thermal/isolate.log)

1. 정격 5개와 반속·125% 4개를 기준으로 압축기 지점만 대조했다. 정지 시 두 회로는 영 출력의 절대오차만 확인했다. 설계값에서 14상태를 먼저 적분한 뒤 순간 압축기 계산에서만 입력 조합을 바꿨다. 측정값을 넣은 결과는 독립 예측 성능에 합산하지 않는다.
2. 고정 압력 예측에서 축동력·유량은 각각 0/9 통과했다. 압력 두 개만 측정값으로 교체하면 축동력 5/9, 유량 3/9가 통과한다. 특히 정격 속도 5개는 축동력 최대 상대차 2.484×10⁻⁸ 미만이다. 흡입 엔탈피만 교체하면 각각 0/9, 1/9다.
3. 압력과 엔탈피를 모두 넣으면 각각 9/9가 통과한다. 축동력 최대 상대차 5.593×10⁻¹⁴ 미만, 유량 2.037×10⁻¹⁴ 미만이다. 정격 압력 연성과 변속 시 증발기 출구 비엔탈피 예측을 우선 검토한다. 이 분석은 응축기·증발기 열량의 초기 오차를 설명하지 않는다.

저장소 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/thermal/isolate.jl isolate-new.csv`로 재현한다. CSV의 fixed는 설계 압력, pressures는 양측 압력 재입력, enthalpy는 흡입 비엔탈피 재입력, both는 세 값 재입력이다. 기본 모델 변경은 없다.

## 513a 후속 · 냉동 사이클 과도 계산

[보고서](docs/reports/513a-refrigeration-cycle-thermal.md) · [조건별 44개 비교](docs/handoff/1d/thermal/comparison.csv) · [14상태 벤치마크](docs/handoff/1d/thermal/dynamic.log) · [설정 예제](examples/lib_fluid_systems/refrigeration_cycle_thermal.toml)

압축기와 응축기·증발기 및 등엔탈피 팽창을 연결했다. 설계 고압·저압과 보유 질량을 고정한다. 측정 압력과 엔탈피는 입력하지 않는다. 정격 속도 5회로와 정지·반속·125%의 6회로에서 4개 출력의 최대 상대오차를 각각 검사했다. 단위 316건 통과. 신규 비교 검사 158건 통과, 4개 신호군 미달이다. 44개 조합 중 기준을 만족한 4개는 정지 시 동력과 유량이 0인 조건이다. 나머지 40개는 10⁻⁷ 초과다. 다음 단계는 수액기와 밸브의 저장량 및 압력 연성이다.

저장소 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/thermal/compare.jl`로 표를 다시 생성한다. `julia --startup-file=no -O0 docs/handoff/1d/verify.jl`에도 신규 비교를 포함했다. 아래 이전 전체 시험의 결과와 구분한다.

## 510a 후속 · 판형 혼합물의 구역별 저장량

[계산식과 재현](docs/reports/510a-mixed-storage.md) · [CLI 예제](examples/lib_fluid_systems/plate_condenser_mixed.toml) · [독립 경계 진단](docs/handoff/1d/zones/README.md) · [비교 로그](docs/handoff/1d/zones/comparison.log)

기본 모델은 보존했다. 선택형 `mixed_storage`는 다른 초기 건도 8개의 60 µs 자료로 구역별 질량 민감도를 정한다. 0.20·0.35·0.50·0.80의 1 ms 과도 궤적을 입력하지 않고 계산했다. 6개 세분 조건에서 두 풀이의 최대 열량 상대차는 4.320×10⁻⁹ 미만이다. 판형 295건, 기존 비교 664건과 신규 124건 통과. 건도 0.35의 원본 10 µs에서는 1.65303×10⁻⁷로 두 풀이 모두 기준 초과다. 기존 5상태 원본 미달도 보존했다.

다음에는 정체 응축 초기 구간을 넘어 별도의 압력·온도·형상에서 경계식을 평가하고, 초기 계측 의존성을 줄인다. [경계 고정과 재입력 실험](docs/handoff/1d/zones/integrate.log) 130건은 오차 분리용이다. 아래 전체 시험은 이 변경 전의 기록이다.

## 2026-12-22 최종 검증 · 다음 작업은 510a 판형 혼합물

[로컬 전체 검사 로그](docs/handoff/1d/restored/full-local.log) · [GitHub 복원 검사](docs/handoff/1d/restored) · [3D 별도 인계](https://github.com/miziyo/nuri/blob/codex/backup-3d-wallcht-20261222/HANDOFF.md)

이 PC에서 최종 1D 소스를 고정한 사본으로 `test/runtests.jl`을 실행했다. Julia 1.13.3에서 종료 코드 0을 확인했다. 패키지 155,136건, 명령행 검사 32건, 문서·정리 검사 8,547건이 통과했다. 이 실행이 호출한 `benchmarks/run.jl`도 정상 종료했고 수렴 차수 출력 검사가 통과했다. 벤치마크의 내부 개별 건수는 상위 로그에 집계되지 않는다.

다른 분야는 로컬과 백업 브랜치의 이력이 다르다. 1D 유체 관련 389개 파일은 줄바꿈을 제외하고 일치했다. GitHub 복원본의 유체 시험은 아래에 구분했다. 원본 Simscape의 알려진 미달과 측정 상태 입력에 의존하는 검증은 계속 남아 있다. 신규 11개를 포함해 전 운전 조건이 일치한다는 뜻으로 해석하면 안 된다.

다음 AI는 아래 PowerShell 환경 설정 후 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/mixture/replay.jl`로 시작한다. 과도 모델을 수정한 뒤 유체 검사와 `julia --startup-file=no -O0 test/runtests.jl`을 다시 실행한다. 1D는 현재 브랜치에서, 3D는 위 링크의 60109a1에서 이어간다.

## 여기서 시작 · 1D 최신 상태

유체 172개 전부에 비교 자료가 있다. 전체 목록은 942/1,096개다. 정격점과 초기값만 비교한 블록도 포함한다. 아래의 최초 백업 정보와 과거 보고서보다 이 요약과 각 후속 기록을 우선한다. [3D 인계](https://github.com/miziyo/nuri/blob/codex/backup-3d-wallcht-20261222/HANDOFF.md)는 별도 브랜치다. 두 브랜치 모두 main에 병합하지 않았다.

| 다음 순서 | 남아 있는 문제와 재현 자료 |
|---|---|
| 1 | [510a 판형 혼합물](docs/handoff/1d/mixture) 초기 건도 0.35에서 원래 5상태 과도 오차가 10⁻⁷을 초과한다. 구역별 질량과 압력부터 독립 계산한다. 기체·판형 단상은 확인했다. 습공기 원본 2·4번은 미달이고 작은 적분 간격에서는 통과한다. |
| 2 | [513a 냉동 사이클](docs/reports/513a-refrigeration-cycle.md)에서 압축기 측정 상태 재입력까지 통과했다. 원래 ode15s 5번은 초기 미수렴이다. 다음에는 ode23t 검증 자료로 응축기와 증발기 열량 및 폐회로 과도를 독립 예측한다. |
| 3 | [512a](docs/reports/512a-three-zone-pipe.md) 원본 10·14·16·20·22번 및 [507a](docs/reports/507a-heat-transfer.md) 원본 58·59번의 미달을 보존했다. 원본 시간 간격과 정밀 재계산을 구분한다. 기준과 허용오차는 바꾸지 않는다. |

### GitHub 복원 검증

c4e30fe에서 [유체 단위 33,234건](docs/handoff/1d/restored/check-units.log), [추가 11개 단위 2,245건과 비교 1,644건](docs/handoff/1d/restored/check-verify.log), [3구역 관](docs/handoff/1d/restored/check-prod11.log), [속도비 20건](docs/handoff/1d/restored/check-speed_check.log)을 실행했다. 507a는 별도 1,384건 통과와 알려진 미달 4건이다. 3구역 관의 진단 출력에는 기준 초과도 있으므로 종료 코드만으로 물리 오차를 판정하지 않는다. ac7779d에서 [혼합물 57건](docs/handoff/1d/restored/check-mixture.log)을 재실행했다. 두 복원본 모두 유체 소스·시험·예제·벤치마크 389개가 로컬 고정 사본과 줄바꿈 정규화 후 일치한다. 검사 사이에 중복이 있어 건수를 합산하지 않는다.

Windows PowerShell에서 이 브랜치 루트로 이동해 실행한다. Julia 1.13.3 실행 파일을 지정해도 된다.

```powershell
$env:JULIA_DEPOT_PATH = "$PWD\.codex-depot;"
$env:JULIA_LOAD_PATH = ((Get-ChildItem packages -Directory | ForEach-Object FullName) -join ';') + ';@stdlib'
$env:OPENBLAS_NUM_THREADS = 1
foreach ($file in 'units','verify','cross/prod11','compressor/speed_check','mixture/replay') {
    julia --startup-file=no -O0 "docs/handoff/1d/$file.jl"
    if ($LASTEXITCODE -ne 0) { throw $file }
}
```

작업별 검증이 끝날 때마다 이 문서 상단을 갱신하고 백업 브랜치에 추가한 후 원격 커밋을 확인한다. 병합은 사용자가 결정한다.

## 510a 판형 혼합물 · 오차 분리

[측정 자료 및 코드](docs/handoff/1d/mixture) · [재입력 시험 57건](docs/handoff/1d/mixture/replay.log)

- 이 PC의 Simscape R2026a에서 초기 건도 0.20, 0.35, 0.50, 0.80의 7개 적분 조건을 기록했다. 파일당 101시점이며 전체 시간은 1 ms다. 측정 압력과 출구 온도를 입력하면 707시점의 열량 최대 상대차가 1.514×10⁻⁹ 미만이다. 이 값은 독립 과도응답의 오차로 쓸 수 없다.
- 건도 0.35에서 원본 10 µs를 재현했다. 0.25 µs와의 최대 열량 상대차가 10 µs에서 1.6561×10⁻⁷, 1 µs에서 5.035×10⁻¹¹ 이하다. 원본과 허용오차는 보존했다. 기존 5상태 모델의 10⁻⁷ 초과는 미해결이다.
- 1 µs에서 액체 질량은 약 0.90369 g 감소하고 혼합물 질량은 0.90453 g 증가한다. 전체 증가량은 약 0.0008374 g이다. 다음에는 구역별 질량 교환과 압력 변화를 풀고, 두 입구 유량 및 내부에너지와 함께 검증한다. 비교할 때 단일 유효 체적과 구역별 체적의 차이를 유의한다.

저장소 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/mixture/replay.jl`로 재실행한다. 아래 MATLAB 명령으로 원본과 별개 폴더에 다시 계측할 수 있다. 재계측 폴더를 replay.jl의 첫 인수로 주면 된다.

```matlab
addpath('benchmarks/matlab','docs/handoff/1d/mixture')
out = tempname;
mkdir(out)
for n = [1 10 20 40]
    record_mixed(out,0.35,n)
end
for x = [0.20 0.50 0.80]
    record_mixed(out,x,10)
end
```

## 510a 판형 유로와 저장량

[판형 보고서](docs/reports/510a-phase-plate.md) · [단위 583건, 벤치마크 664건 통과](docs/handoff/1d/plate-final.log)

단상으로 초기화한 판형 응축기에서 마찰과 저장 체적을 고쳤다. 1 ms 액체 3조건과 증기 1조건은 두 선형 풀이에서 최대 2.410×10⁻⁹ 미만이다. [초기 건도 0.35](docs/handoff/1d/plate-mixed-state.log)는 액체와 혼합물의 구역별 질량을 함께 풀어야 한다. 기존 등가 관을 유지했다. 101시점 오차 3.930×10⁻⁷ 미만으로 10⁻⁷ 기준을 초과했다. 다음에는 이 조건의 입력 압력, 각 구역 질량, 상 경계 이동부터 재현한다.

실행은 아래의 환경 설정 후 `julia --startup-file=no -O0 docs/handoff/1d/verify.jl` 및 `julia --startup-file=no -O0 docs/handoff/1d/units.jl`이다. 현재 일반 1D 작업은 이 브랜치에서 잇는다. 최초 백업 항목은 당시 자료이므로 이 위쪽 변경과 후속 보고서가 우선한다.

## 513a 냉동 사이클 압축기 과도응답

[계산식과 제한](docs/reports/513a-refrigeration-cycle.md) · [실행 로그](docs/handoff/1d/compressor/final_verify.log) · [속도별 실측 비교](docs/handoff/1d/compressor/speed_check.jl)

원래 ode15s의 5번 초기 미수렴은 계속 기록한다. 같은 허용오차의 ode23t로 다섯 회로와 세 시간 간격에서 1 ms를 완주했다. 1,515개 **측정 상태를 입력한** 순간 압축기 축동력은 최대 상대차 4.286×10⁻¹⁴ 미만이다. 단위 200건, 대조 245건, 별도 속도비 20건 통과. 응축·증발기의 순간 열량을 포함한 독립 폐회로 예측은 남았다.

예제는 `julia --startup-file=no -O0 bin/nuri.jl run examples/lib_fluid_systems/refrigeration_cycle_compressor.toml`이다. R2026a 비교는 benchmarks/matlab에서 `simscape_lib_fluid_systems_refrigeration_cycle([],1:5,true)`로 재현한다. 별도 속도 시험은 루트에서 `julia --startup-file=no -O0 docs/handoff/1d/compressor/speed_check.jl`로 실행한다.

## 510a 정체 기체·습공기 과도응답

[저장 질량 및 전도항 수정](docs/reports/510a-phase-exchange.md) · [단위 318건 및 벤치마크 662건 통과](docs/handoff/1d/phase-gas.log). 1 ms 101시점에서 기체 5조건은 원본 기준 6.80×10⁻⁹ 미만, 습공기 5조건은 0.5·0.25 µs 세분본 기준 1.26×10⁻⁹ 미만이다. 습공기 원본 2·4번의 초과는 별도 추적한다. 정체점의 관측 근사이며 긴 구간과 관통 유량은 추가 검증이 필요하다. 재현은 루트에서 `julia --startup-file=no -O0 benchmarks/lib_fluid_systems/bench_phase_exchange.jl`로 한다. 다음 과제는 판형 증기·혼합물이다.

## 512a 고유량 공존 재검사

[보고서](docs/reports/512a-three-zone-pipe.md)와 [실행 로그](docs/handoff/1d/moving.log)를 우선한다. 10 ms 원본과 허용오차를 보존했다. MATLAB에서 최대 간격만 125 µs로 줄인 7회로의 7개 신호가 두 선형 풀이에서 모두 통과했다. 최대 상대차 9.255×10⁻⁸, 기존 288건·추가 231건 통과. 원본 10·14·16·20·22번 미달은 남는다. Julia 물리식은 바꾸지 않았다. 별도 폴더에서 `simscape_lib_fluid_systems_three_zone_pipe([],'moving')`로 재현한다. 다음 과제는 정격 및 과도 열교환기다.

## 최초 백업 정보

이 브랜치 `codex/backup-1d-155-20261222`의 최신 커밋부터 시작한다. 이전 백업 da664c4 이후 38개 블록이 늘었다. 기준 1b7cd85 대비 [추가 목록](docs/handoff/1d/added.csv)은 155개다. 사건 재시작 보완도 이미 들어 있다. 이전 누적 패치를 중복 적용하지 않는다. [병렬 3D 기록](https://github.com/miziyo/nuri/blob/codex/backup-3d-wallcht-20261222/HANDOFF.md)은 별도 브랜치다.

## 범위

[유체 계통 172개](docs/lanes/lib_fluid_systems.md)에 비교 기록이 있다. 전체 도감 1,096개 중 942개에 비교 기록이 있다. 정격점·초기값만 비교한 경우도 포함한다. 도감에서 비어 있는 154개는 전기 109개, 구동계 42개, 배터리 3개다. 각 블록의 전 운전 조건 일치 여부는 아래 보고서를 따른다.

| 우선순위 | 작업과 미완료 조건 |
|---|---|
| 1 | [512a](docs/reports/512a-three-zone-pipe.md) 공존 11번은 7신호 통과. 10번 열량 1.101×10⁻⁷과 분율 최대 6.867×10⁻⁷이 기준 초과. 14·16·20·22번도 진단 필요. [재현 코드](docs/handoff/1d/cross/prod11.jl)로 두 선형 풀이와 구역별 수지를 확인한다. |
| 2 | [510a](docs/reports/510a-phase-exchange.md) 기체·습공기 및 판형 증기·혼합물 과도 차이. 습공기 350 K에서 시간 간격을 1 µs 이하로 줄여도 약 3.33×10⁻⁶ 차이가 남는다. 정격형 4개는 설계 열부하 대조만 완료했다. |
| 3 | [513a](docs/reports/513a-refrigeration-cycle.md) 냉동 사이클 정격 5조건 통과. 과도 5번은 1.18447 µs 부근에서 Simscape 미수렴, 순간 동력은 최대 0.621% 차이. [511a](docs/reports/511a-receiver-2p.md) 수액기는 두 상 공존 범위만 검증했다. |
| 4 | [507a](docs/reports/507a-heat-transfer.md) 원본 58·59번의 4건은 Simscape 초기 적분 오차로 알려진 미달이다. 같은 ode15s에서 정밀도를 높인 62·63번은 4.84×10⁻⁹ 미만. 원본과 해석해, 허용 오차를 유지한다. |

## 재현

루트에서 Windows Julia 1.13.3으로 실행했다. 저장소의 AGENTS.md와 [분야별 규칙](docs/lanes/README.md)을 먼저 읽는다. 로컬 전용 폴더 없이 아래 명령으로 실행할 수 있다. Julia 경로는 설치 위치를 사용한다.

```powershell
$env:JULIA_DEPOT_PATH = "$PWD\.codex-depot;"
$env:JULIA_LOAD_PATH = ((Get-ChildItem packages -Directory | ForEach-Object FullName) -join ';') + ';@stdlib'
$env:OPENBLAS_NUM_THREADS = 1
julia --startup-file=no -O0 docs/handoff/1d/verify.jl
julia --startup-file=no -O0 docs/handoff/1d/units.jl
julia --startup-file=no -O0 docs/handoff/1d/cross/prod11.jl
julia --startup-file=no -O0 test/runtests.jl
```

기준 데이터는 [R2026a 대기열](benchmarks/matlab/queue/lib_fluid_systems.txt) 마지막 다섯 식을 별도 사본의 benchmarks/matlab에서 직접 실행한다. run_queue는 이미 완료된 줄을 건너뛴다. 85개 CSV가 원본과 바이트 단위로 일치했고 Git의 LF 정규화 후 12개는 줄바꿈만 다르다. [파일별 원본 해시](docs/handoff/1d/reference-sha256.csv)를 참고한다.

[복원본 단위 검사](docs/handoff/1d/units-final.log) 32,894건, [신규 11개](docs/handoff/1d/verify-final.log) 단위 1,905건·비교 1,166건 통과. [로컬 고정 사본 전체 검사](docs/handoff/1d/suite-final.log) 패키지 154,796건과 벤치마크 프로세스, CLI 통과. 로컬 고정 사본은 다른 분야의 이력이 이 브랜치와 다르며 유체 소스·시험·예제·벤치마크 386개는 LF 기준 동일했다. 실행 중 파일을 바꾸면 이전 모듈과 새 시험이 섞이므로 새 프로세스에서 재실행한다.

검증 단위가 끝나면 기존 커밋을 보존하면서 이 문서에 변경·명령·결과·남은 실패·다음 작업을 추가하고 백업 브랜치와 원격 해시를 대조한다. main 병합은 사용자가 결정한다.
