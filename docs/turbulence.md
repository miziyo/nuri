# 난류 이어서 하기 (작업 137 ~ 137n 다음, 2026-12-26)

`packages/NuriFlow3D`의 난류를 이어서 맡을 사람이나 AI를 위한 글이다. 이 글만 읽고 다음 작업을 시작할 수 있게 썼다.
값의 전체 목록은 [accuracy.md](accuracy.md), 튜토리얼 표는 [openfoam-tutorials.md](openfoam-tutorials.md)에 있다.

## 지금 상태

- 작업 137 ~ 137n은 끝났다. 하던 중에 멈춘 코드는 없다.
- OpenFOAM 기본 튜토리얼 41개: 맞음 37, 맞지 않음 1 (`hotRadiationRoom`), OpenFOAM을 기준으로 쓸 수 없음 3 (`hotRoom` 3개. 식과는 −3.5 %).
- 기본 모형은 Realizable k-ε과 벽 법칙이다 (2026-12-23 사용자 결정). k-ω SST는 고를 때만 켜진다.

| 되는 것 | 보고서 |
|---|---|
| 관과 부품 안의 난류 (정상), 온도, 고체와 잇기 | 137, 137b |
| 1D 회로와 이은 부품 (정상만), 경계층 | 137d |
| 시간 변화 / 부력, 도는 유입 / 비스듬한 다공질 / 기체의 복사 | 137e / 137f / 137g / 137h |
| k-ω SST | 137i |
| 벽의 자연 대류 식 (높이, 데워진 층 밖의 온도, 흐름과 합치기) | 137j, 137k, 137l |
| 정상 해를 음해법으로 빨리 찾기 | 257, 258 |
| 벽 옆 칸만 나누기 | 260, 261, 262 |

## 남은 불합격

| 문제 | 값 (한계 10 %) | 아는 까닭 |
|---|---|---|
| `hotRadiationRoom` 옆벽의 복사열 | **−19 %** (칸을 반으로 줄이면 −14 %) | 아래 "방의 옆벽" |
| `buoyantCavity` 벽의 열, 실험과 | k-ε +17 %, SST −14 % | 두 모형의 한계로 보인다. 같은 SST의 OpenFOAM과는 +8.4 %로 맞는다 (137i) |
| 평판 (`turbulentFlatPlate`), 관-통-관, 날개 (`airFoil2D`) | 값은 한계 안. 정상 판정 (변화율 1e-4)만 불합격 | 속도가 조금씩 계속 흔들린다 |

날개의 저항은 −21 %다. 한계를 정하지 않은 값이라 판정하지 않는다.

### 방의 옆벽

- 판정 기준은 벽까지 가는 칸으로 끝까지 푼 OpenFOAM이다 (`radiation_room_settled`). 2026-12-26에 사용자가 정했다. 전의 기준 (`radiation_room_fine`)은 난류 에너지가 덜 풀려서 값만 적는다.
- 옆벽의 복사열은 큰 두 값의 작은 차이다. 309 W의 차이는 상자가 내는 복사열의 2 %다.
- 남은 까닭: 상자 윗면의 대류 열이 많고 (1,333 W, 기준 853 W), 뜨거운 기둥이 부딪치는 천장의 열이 적다 (131 W, 기준 358 W).
- 같은 방법 (칸 0.25 m, Realizable k-ε, 벽 법칙)으로 푼 OpenFOAM과는 네 벽 모두 10 % 안이다. 그래서 식을 잘못 푼 증거는 없다.
- OpenFOAM도 난류 모형에 따라 윗면의 열이 23~45 % 다르다. 기준도 정답이 아니다.

**되풀이하지 않는다.** 시험하고 버린 것:

| 시험 | 옆벽 | 보고서 |
|---|---|---|
| 부력이 만드는 난류 | −15 % | 137n |
| 부딪치는 흐름의 열 (정체점 식) | −19 %, 1.7배로 −18 % | 137n |
| 윗면의 열을 기준에 맞춰 줄임 (까닭 확인용) | −12 % | 137n |
| 벽 옆 칸 나누기 | 불합격 그대로 | 262 |
| SST | 나아지지 않음 | 137j |

다른 문제에서 버린 것: 두 층 모형 (`buoyantCavity`에서 열 −36 %)과 계단 흐름의 SST (다시 붙는 자리 −14 %). 까닭은 보고서 137i에 있다.

다음에 해 볼 만한 것: 측정값이 있는 비슷한 방을 찾아 기준을 하나 더 만든다. 모형마다 답이 다르므로 식을 고치기 전에 이것이 먼저다.

## 다음 후보

1. `wall_law_share`를 k-ε에도 쓴다. 지금은 SST에서만 쓴다 (`law_speed`). 날개의 저항과 k-ε의 평판에 도움이 될 수 있다. 관, 비스듬한 관, 튜토리얼의 값을 모두 다시 재야 한다.
2. 관-통-관의 통 옆벽을 `[wall_refinement]`로 나눈다.
3. 시간에 따라 변하는 1D 회로의 난류. 막는 곳은 `turbulence_obstacle`의 `circuit`이다.
4. 벽 옆 칸 나누기에 SST와 시간 변화를 넣는다.

## 코드의 자리 (`packages/NuriFlow3D/src/`)

| 파일 | 하는 일 |
|---|---|
| `internal_turbulence.jl`, `turbulence_model.jl` | k-ε과 벽 법칙 |
| `shear_stress_transport.jl` | k-ω SST, `wall_law_share` |
| `turbulent_heat.jl`, `internal_buoyancy.jl` | 난류의 열, 벽의 자연 대류 식, 부력 |
| `internal_radiation.jl` | 기체의 복사 (P1) |
| `implicit_march.jl`, `implicit_heat.jl` | 정상 해를 찾는 음해법 |
| `refined_*.jl` | 벽 옆 칸 나누기 |

## 확인하는 명령

```
julia -t 2 --project=. benchmarks/long_openfoam_radiation.jl light room     # 방. 지금 room은 15개 통과, 4개 불합격
julia -t 2 --project=. benchmarks/long_openfoam_buoyant.jl room cavity board pipe
julia -t 2 --project=. benchmarks/long_openfoam_turbulent.jl                # plate는 이름을 적어야 돈다
julia -t 2 --project=. benchmarks/long_openfoam_porous.jl
julia -t 4 --project=. benchmarks/long_flow3d_turbulence.jl
julia -t 4 --project=. benchmarks/long_flow3d_turbulent_heat.jl
```

- `room`의 불합격 4개: 끝까지 푼 기준의 옆벽 1개, 튜토리얼 그대로의 기준 (참고)의 바닥, 천장, 옆벽 3개.
- 모형을 바꾸면 위의 벤치마크를 모두 다시 돌린다. 한 문제에 맞춘 식이 다른 문제를 틀리게 한 일이 여러 번 있었다.
- OpenFOAM 기준을 만드는 명령은 `benchmarks/openfoam/*.sh`에 있다. 준비는 `benchmarks/openfoam/tutorials.sh`의 앞부분에 있다. `radiation_room_settled.sh`는 단계마다 나누어 풀었고, 한 번에 이어 돌려 보지는 않았다.

## 조심할 것

- **OpenFOAM의 답을 믿기 전에 확인한다.** 온도, 열의 균형, 난류 에너지 k의 평균이 모두 정해졌는지 본다. 137m은 이것을 보지 않아 틀린 까닭을 적었다. `realizableKE`의 난류가 꺼진 튜토리얼도 있었다 (TJunction, 평판).
- `buoyantSimpleFoam`은 온도가 정해지기 전에 `residualControl`로 멈춘다.
- 다른 툴과 다르면 모형, 칸, 경계 조건이 같은지 먼저 본다. 같은 방법으로 푼 OpenFOAM을 하나 만들면 까닭을 빨리 좁힌다.
- 있던 기준 자료를 덮어쓰지 않는다 (AGENTS.md). 새 파일로 더하고, 판정 기준을 바꾸는 일은 사용자에게 묻는다.
- 열린 부력 흐름의 출구에서 압력을 고정하면 발산한다. 전압력 0으로 둔다.
- 비스듬한 다공질의 가로 저항은 50배까지만 쓴다. 더 세면 가짜 압력이 생긴다.
- `advance_heat!`와 음해법 파일은 스레드 "다른 툴보다 느리거나 덜 정확한 것 고치기"도 고친다. 고치기 전에 main의 최근 변경을 본다.
