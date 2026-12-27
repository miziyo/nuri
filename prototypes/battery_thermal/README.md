# Nuri의 1D 전지에서 3D 온도까지

[series4.toml](series4.toml)은 그대로 풀 수 있는 Nuri 1D 회로다. 전지의 이름과 배치를 읽어서 셀과 냉각판을 만들고 셀마다 회로에서 계산한 발열을 넘긴다. 도면을 다시 그릴 필요가 없다. 정상 상태는 `heat3d_steady`, 시간에 따른 온도는 `heat3d_transient` 입력으로 저장한다. 배치표는 원래 회로와 별도 파일에 넣어도 된다.

## 1. 처음 실행하기

저장소 루트에서 실행한다. 아래는 PowerShell과 Julia 1.13.3으로 확인한 예다. Julia 실행 파일은 설치 위치에 맞춰 지정한다. 예제의 출력 파일과 폴더는 새 이름을 쓴다. 시험용 GPU, Simscape, Gmsh는 이 과정에 필요 없다.

```powershell
$root = (Get-Location).Path
$env:JULIA_DEPOT_PATH = "$root\.codex-depot;"
$env:JULIA_LOAD_PATH = ((Get-ChildItem "$root/packages" -Directory | Sort-Object Name | ForEach-Object FullName) -join ';') + ';@stdlib'
$env:OPENBLAS_NUM_THREADS = "1"
$env:JULIA_NUM_THREADS = "1"
$julia = "$env:USERPROFILE\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
$p = "prototypes/battery_thermal"
& $julia --startup-file=no "$p/native_case.jl" "$p/series4.toml" module3d.toml 0.002 mean
& $julia --startup-file=no bin/nuri.jl run module3d.toml
```

네 셀의 발열은 순서대로 0.864, 1.296, 1.728, 1.008 W다. 12 A 방전 때 4.896 W가 들어가고 C03이 가장 뜨겁다. 합성 입력을 썼으며 실제 전지의 안전 온도를 추정하는 자료로 쓰면 안 된다.

Julia에서 바로 부를 수도 있다. 아래 코드는 위의 PowerShell에서 설정한 경로를 그대로 쓰는 새 Julia 세션에서 실행한다.

```julia
using NuriCore
include("prototypes/battery_thermal/native_case.jl")
using .NativeModule
source = NuriCore.load_case("prototypes/battery_thermal/series4.toml")
layout = source.params["thermal_layout"]
result = native_module_case(source, layout; selection="mean", spacing_m=0.002)
result.powers
result.trace.current_A["C03"]
result.generated["part"][3]["source"]
```

## 2. 내 회로를 쓰려면

- `[case].solver = "system"`인 회로에서 전지들이 들어 있는 `electrical_network` 또는 `physical_network` 블록 하나의 이름을 `[thermal_layout].block`에 적는다. 등가회로, 표 기반 전지, 시스템 수준 전지, 단일 입자 전지를 시험했다. 열 포트가 있을 때도 셀마다 한 번만 센다.
- `[thermal_layout]`에 셀의 세 변, 두 방향의 중심 간격, 냉각판 두께, 각 재료의 열전도율, 접촉 열전달계수, 냉각 온도와 대류 계수를 SI 단위로 넣는다. [배치 예](series4.toml)의 끝부분을 참고한다. 전기 회로에서 알 수 없는 치수와 물성은 입력해야 한다.
- `전지 셀 A`, `Battery Equivalent Circuit`처럼 이름 중간에 일반 공백을 쓸 수 있다. 공백을 지우거나 바꾸지 않는다. 쉼표, 줄바꿈, 탭, 경로 구분자와 양 끝의 공백은 허용하지 않는다.
- `[[thermal_layout.cell]]`마다 회로의 전지 이름을 `id`로 쓰고 [열, 행] 번호를 1부터 `slot`에 넣는다. 자동으로 배치하려면 이 표들을 모두 빼고 `[thermal_layout]`에 `columns = 2`처럼 한 줄의 셀 수만 쓴다. 회로에 나온 순서대로 놓는다. 두 방식을 섞지 않는다.
- 회로 파일을 보존하려면 `native_case.jl my1d.toml my3d.toml 0.002 mean mylayout.toml`로 따로 넘긴다. `mean`은 저장 시각 간격을 반영해 사다리꼴로 평균을 낸다. `last`는 마지막 발열이다. 급격히 바뀌는 부하는 1D 출력 간격도 줄여 수렴을 확인한다.
- 3D는 정상 열전도다. 발열의 단위는 W, 체적 열원은 W/m³이고 셀마다 `q = Q / V`다. 1D에서 3D로 한 번 넘긴다. 3D 온도에 따라 전지 저항을 다시 바꾸거나 충방전 시간에 따른 3D 과도 온도를 풀지는 않는다.
- [물길 예](channel_layout.toml)는 저장소의 기존 STEP 냉각판과 별도 치수를 쓴다. 아래 명령은 고체 5개와 물길 하나를 풀어 열수지, 벽면 오차, 온도를 기록한다. 여기서 바꿀 수 있는 대상은 이 냉각판의 운전 조건이다.

```powershell
& $julia --startup-file=no "$p/channel.jl" "$p/series4.toml" "$p/channel_layout.toml" channel-result.toml
```

## 3. 온도 분포를 직접 보고 확인하려면

첫 명령은 평판 3개 격자에서 1D 파형과 3D 케이스, 온도 표본, 원래의 선형계와 풀이 요약을 저장한다. 둘째는 물길 5개 조건을 검증한다. 셋째는 셀당 1 W를 넣은 응답을 구하고 직접 푼 결과와 비교한다. 마지막 명령은 Python 3.11 이상에서 표준 라이브러리만 쓴다.

```powershell
& $julia --startup-file=no "$p/run_module.jl" "$p/series4.toml" module-out 0.004 0.002 0.001
& $julia --startup-file=no "$p/test_channel.jl" channel-out
& $julia --startup-file=no "$p/test_response.jl" response-out
python "$p/render_demo.py" module-out nuri-battery.html channel-out response-out
```

생성한 HTML을 연다. 설치나 서버가 필요 없다. 화면 생성기는 제공한 **4셀 예제 전용**이다. 임의의 회로는 1절의 변환기와 표준 Nuri 솔버로 푼다. 화면에서 전류와 저항을 바꾸면 `Qᵢ = I²Rᵢ`와 열 응답을 합산한다. 물성, 배치, 냉각 조건을 고정했을 때만 유효하다. 바뀐 조건에서 표시하는 최고 온도는 5,265개 표본 중 가장 큰 값이다. 물길 탭은 미리 푼 조건을 고른다. 내려받은 회로와 배치 파일로 수치를 다시 풀 수 있다.

화면의 비교표는 같은 합성 예제에서 따로 측정한 기록이다. 새 사용자의 컴퓨터에서 잰 시간으로 해석하면 안 된다. 재현 방법과 시험 범위는 [검증 절차](verification.md)와 [보고서](../../docs/reports/320a-battery-thermal-bridge.md)에 있다.

## 4. 방전과 냉각 과정 보기

[drive4.toml](drive4.toml)에 1D 부하, 4개 전지, 배치, 열용량과 초기 온도가 있다. 60초 동안 방전 전류를 12 A까지 올리고 180초 동안 유지한다. 다시 60초 동안 전류를 줄인 뒤 300초 동안 식힌다. 1절에서 정한 환경과 3절의 출력 폴더를 쓴다.

```powershell
& $julia --startup-file=no bin/nuri.jl run "$p/drive4.toml"
& $julia --startup-file=no "$p/run_transient.jl" "$p/drive4.toml" drive-out 0.002 4
& $julia --startup-file=no bin/nuri.jl run drive-out/case.toml
python "$p/render_demo.py" module-out battery-time.html channel-out response-out drive-out
```

**시간 변화**에서 재생하거나 그래프를 누른다. 화살표 키로 기록을 한 칸씩 이동할 수 있다. **최고점**은 286.25초의 C03을, **끝으로**는 600초의 냉각 결과를 확인할 때 쓴다. **이력 CSV**는 전체 기록을, **표본 CSV 저장**은 보고 있는 시각의 3D 온도를 저장한다. **1D 회로**와 **3D 입력**도 이 탭의 조건을 따른다. 다른 탭에서 바꾼 전류와 저항은 시간 변화 탭에 적용하지 않는다.

3절의 결과 없이 변환과 계산만 하려면 앞의 세 명령이면 된다. 변환만 할 때는 다음과 같이 쓴다.

```powershell
& $julia --startup-file=no "$p/transient_case.jl" "$p/drive4.toml" drive-case.toml 0.002 4
```

- 마지막 두 수는 목표 격자 간격 [m]과 1D 표본 사이를 3D에서 몇 번 나누어 계산할지 정한다. 여기서는 5초 간격을 4등분해 1.25초마다 적분한다.
- 회로를 그대로 쓰려면 `thermal_layout`과 `thermal_inertia` 두 표를 옮긴 별도 TOML 경로를 끝에 더한다. 셀 크기와 간격, 냉각판 두께, 열전도율, 밀도, 비열을 지정한다. 임의의 1D 회로만으로 빠진 물성을 추측하지 않는다.
- `history.csv`의 전류 부호는 회로와 같다. 예제의 방전은 음수다. 화면은 방전 전류의 크기를 쓴다. 셀의 `contact_W`는 셀에서 판으로 흐를 때 양수다. 판의 열유속 적분은 반대 부호다.
- 1D에서 구한 **발열** 사이를 직선으로 잇는다. 전류가 급히 변할 때는 1D 기록 간격도 줄인다. 3D 시간 간격만 줄여서는 그 사이의 전류 변화를 복원할 수 없다.
- 현재 전기에서 열로 한 번 전달한다. 열에 따라 저항과 회로를 다시 푸는 기능, 실측 비교, 상용 모델 읽기는 이 예제의 범위에 없다.

```julia
include("prototypes/battery_thermal/run_transient.jl")
using .ModuleHistory
result = solve_history("prototypes/battery_thermal/drive4.toml", "drive-api"; spacing_m=0.002, substeps=4)
result.history.hottest.time_s
result.history.hottest.maximum_K - 273.15
last(result.history.rows).balance_J
write_temperature_samples(joinpath("drive-api", "field.csv"), result)
```

[검증 절차](verification.md)와 [온도 이력 보고서](../../docs/reports/320a-battery-transient.md)에 시간 간격과 격자에 따른 차이가 있다.

## 5. 내 전지 모듈을 화면에서 보기

자기 회로를 풀고 그 결과를 보려면 `view_module.jl` 한 번이면 된다. 1절처럼 Julia와 패키지 경로를 설정한다. 1D 회로에 배치표를 넣어도 되고 별도 파일을 지정해도 된다. 처음 시험할 때는 아래의 예제를 쓸 수 있다. 3절과 4절의 결과 파일, 별도 서버, Python이 필요 없다.

```powershell
$p = "prototypes/battery_thermal"
& $julia --startup-file=no "$p/view_module.jl" "$p/drive5.toml" five 0.004 2 "$p/layout5.toml"
Start-Process -FilePath "five/view.html"
```

- [다섯 셀 회로](drive5.toml)를 그대로 읽고 [배치표](layout5.toml)의 `columns = 3`에 따라 첫 줄에 3개, 다음 줄에 2개를 놓는다. 계산 예제의 물성과 치수는 합성값이다. 자신의 회로에 쓸 때는 2절과 4절을 보고 치수와 재료, 냉각 조건을 지정한다.
- 출력은 새 폴더에만 쓴다. `case.toml`은 표준 3D 해석 파일이다. `history.csv`에는 시각별 열량과 부품별 온도·전류·열전달률이 있다. `field.csv`에는 부품마다 9 × 9 × 13개 위치의 온도가 있다. 이 수는 화면 표본 수다. 해석 격자는 별도로 정한다.
- `view.html` 하나만 옮겨도 볼 수 있다. 화면에 회로 원본을 넣지 않는다. 생성한 3D 입력과 모든 결과는 들어 있으므로 공유 전에 확인한다. 파일은 외부로 정보를 보내지 않는다.
- 처음에는 가장 뜨거운 부품과 시각을 보여 준다. 셀을 눌러 선택하고 **재생** 또는 시간 막대로 이동한다. **위에서**와 **셀 단면 높이**를 쓰면 가려진 칸을 볼 수 있다. **냉각판만**을 켜면 판의 온도에 색 범위를 맞춘다. **결과 저장**에서 3D 입력, 전체 이력, 현재 시각의 모든 표본을 내려받을 수 있다.
- 4절에서 계산한 결과 폴더에 세 파일이 있으면 `& $julia --startup-file=no "$p/view_module.jl" --render 결과폴더`로 화면만 만든다. 다른 해석의 파일을 섞지 않는다. 시각과 좌표, 부품 순서, 중심 온도를 검사한다.

```julia
include("prototypes/battery_thermal/view_module.jl")
using .BatteryView
folder = "prototypes/battery_thermal"
result = run_module_view(joinpath(folder, "drive4.toml"), "four"; spacing_m=0.002, substeps=4)
result.path
result.history.hottest.maximum_K - 273.15
```

[검증 기록과 한계](../../docs/reports/320a-module-view.md)에 시험 조건과 수치를 적었다. 화면 전용 표본이 실제 열전도 풀이를 대신하지 않는다.

## 6. 내 회로에서 셀 배치를 바꾸려면

1절의 실행 환경에서 명령을 쓴다. 1D 파일의 전지 이름으로 시작한다. 별도 CAD 작업은 필요 없다. 현재 대상은 같은 크기의 직육면체 셀을 한 층으로 올린 평판 냉각 모듈이다.

```powershell
& $julia --startup-file=no "$p/launch_module.jl" edit battery-runs "$p/drive5.toml"
```

1. 새로 만든 `battery-runs/run-001/layout.html`을 연다. 예시값 표시가 있으면 셀 크기, 냉각판 두께, 열전도율, 밀도, 비열, 냉각 조건을 확인하고 바꾼다. 여러 회로망을 발견하면 대상 회로망을 선택한다.
2. 입체도나 평면도에서 셀을 누른다. 열과 행은 1부터다. 빈자리로 보내거나 두 셀의 자리를 맞바꿀 수 있다. **이동 취소**로 직전 배치를 복원한다. 자동 열 수는 셀 수의 제곱근을 올린 값이다. 직접 정한 열 수는 **줄 맞추기**를 눌러 적용한다.
3. **배치표 저장**으로 `drive5.layout.toml`을 내려받는다. 1D 회로와 배치표를 함께 넘긴다. 아래에서는 받은 배치표를 현재 폴더에 두었다.

```powershell
& $julia --startup-file=no "$p/launch_module.jl" run battery-runs "$p/drive5.toml" drive5.layout.toml
```

새 폴더의 `view.html`에서 시각과 공간에 따른 온도를 본다. 두 입력 파일의 순서는 상관없다. 원본과 이름이 같은 `.layout.toml`이 원본 옆에 있으면 원본만 지정해도 된다. 우선순위는 명령에 지정한 표, 원본 옆의 표, 1D 파일의 설정 순이다. 동봉한 drive5를 배치 없이 실행할 때는 layout5를 쓴다. 다른 회로의 치수와 물성이 없을 때는 편집 화면을 연다. 배치표의 열량과 전류는 편집하지 않는다. 매번 1D 회로를 풀어 구한다.

화면에는 길이 mm와 온도 °C를 표시한다. 표에는 m와 K를 기록한다. 자동 목표 격자 간격은 4 mm와 가장 얇은 부품 두께 중 작은 값이다. 더 작은 간격으로 확인하려면 5절의 명령이나 아래 API를 쓴다.

```julia
include("prototypes/battery_thermal/launch_module.jl")
using .ModuleLauncher
circuit = "prototypes/battery_thermal/drive5.toml"
path = launch_module([circuit, "drive5.layout.toml"], "battery-runs"; spacing_m=0.002, substeps=8)
```

[검증 기록](../../docs/reports/320a-module-layout.md)에 배치 변경 후 좌표, 최고 온도, 시간 간격과 열수지 검사를 적었다. 3D 온도를 1D 물성에 다시 반영하는 연성은 남아 있다.

## 두 계산법의 온도 차이 확인

[편집한 5셀 배치](edited5.toml)에서 중심 온도와 각 계산의 가장 높은 온도를 비교했다. [비교 화면 만드는 법](verification.md)으로 `compare5.html`을 만든 뒤 셀과 시각을 고른다. **차이 확대**는 Nuri에서 별도 계산값을 뺀 차이를 보여 준다. **가장 큰 차이**를 누르면 해당 셀과 시각으로 이동한다. 바탕이 되는 [305개 값](../../docs/reports/320a-drive5-centers.csv)과 [검산 결과](../../docs/reports/320a-five-cell-crosscheck.md)를 함께 볼 수 있다.
