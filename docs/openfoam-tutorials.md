# OpenFOAM 기본 열유체 튜토리얼을 Nuri로 풀기 (2026-12-24)

- **목표 (사용자, 2026-12-24):** OpenFOAM의 기본적인 열유체 튜토리얼은 Nuri가 모두 풀 수 있어야 한다.
- 튜토리얼은 OpenFOAM 1912 (`openfoam-examples` 꾸러미)의 것이다. 이름은 그 폴더의 이름이다.
- 기본에서 뺀 것: 연소, 입자, 겹친 격자 (overset), 설계 최적화 (adjoint), 금융, 전자기, 구조, 격자 만들기 예제.
- **"맞음"은 실제로 풀어 OpenFOAM과 비교하고 벤치마크로 남긴 것만 적는다.** 기능이 있어도 풀지 않았으면 "아직 풀지 않음"이다.

| 상태 | 수 |
|---|---|
| 맞음 | 8 |
| 풀었지만 맞지 않음 | 1 |
| 아직 풀지 않음 (기능은 있다고 봄) | 8 |
| 안 됨 (기능이 빠짐) | 25 |

## 맞음

벤치마크: `benchmarks/long_openfoam_tutorials.jl`. 케이스: `examples/openfoam_tutorials/`. "가는 OpenFOAM"은 튜토리얼의 칸을 방향마다 3~4배로 나눈 풀이다.

| 튜토리얼 | 내용 | 가는 OpenFOAM과의 차이 | 참고: 튜토리얼 그대로의 거친 풀이와의 차이 |
|---|---|---|---|
| `icoFoam/cavity/cavity` | 뚜껑이 미끄러지는 공동, Re 10 | 속도 1.2 % (뚜껑 양 끝 1 cm는 뺌) | 3.2 % |
| `icoFoam/cavity/cavityGrade` | 같은 공동, 벽 쪽이 가는 격자 | `cavity`와 같은 문제 | 1.4 % |
| `icoFoam/cavity/cavityClipped` | 모서리를 막은 공동 | 속도 1.6 % | 3.4 % |
| `buoyantBoussinesqPimpleFoam/BenardCells` | 아래를 데운 층의 자연 대류 | 열전달 0.3 %, 가장 큰 속도 0.2 % (높이에 칸 32개). 칸 16개에서는 3.4 %, 1.6 % | 거친 풀이의 열전달은 가는 풀이와 9 % 다름 |
| `interFoam/laminar/damBreak` | 물기둥이 무너져 턱에 부딪힘 | 물 자리 5.0 % (0.2초), 13.5 % (0.4초). 앞끝 3 mm, 0.6 mm | 6.9 %, 24.7 % |

난류가 필요한 것 (작업 137c). 벤치마크: `benchmarks/long_openfoam_turbulent.jl`. 비교한 OpenFOAM 풀이는 Nuri와 같은 난류 모형 (realizableKE)을 쓰고 칸이 더 가늘다. 튜토리얼은 `kEpsilon`을 쓴다. 자세한 것은 [보고서 137c](reports/137c-turbulent-tutorials.md).

| 튜토리얼 | 내용 | OpenFOAM과의 차이 | 주의 |
|---|---|---|---|
| `simpleFoam/pitzDaily` | 뒤로 꺾인 턱을 지나는 난류 | 속도 2.1 %, 바닥에 다시 붙는 자리 −5 %, 압력 회복 +9.3 % | |
| `pisoFoam/RAS/cavity` | 뚜껑이 미끄러지는 공동의 난류 | 속도 4.2 % | |
| `pimpleFoam/RAS/TJunction` | 전압력으로 들어와 둘로 갈라지는 관 | 관마다의 유량 +3.8, +2.1, +5.0 % | 압력을 올린 뒤의 정상 흐름만 비교함 |

`BenardCells`는 정상 해가 하나가 아니다. OpenFOAM에서는 소용돌이가 12개, Nuri의 자동 설정에서는 13개가 된다.
위의 비교는 Nuri도 12개로 시작하게 한 것이다.

## 아직 풀지 않음 (기능은 있다고 봄)

| 튜토리얼 | 쓸 기능 | 확인할 것 |
|---|---|---|
| `laplacianFoam/flange` | 3D 비정상 열전도 (NuriHeat3D) | 형상을 격자 파일에서 꺼내야 함 |
| `interFoam/laminar/damBreakWithObstacle` | 자유 수면 + 장애물 | |
| `interFoam/laminar/waves/stokesI`, `stokesII` | 파도 만들기와 흡수 | 얕은 물의 파도 모양 |
| `interFoam/RAS/floatingObject` | 떠 있는 몸 | 튜토리얼은 난류 모형을 씀 |
| `interFoam/RAS/weirOverflow` | 유입과 유출 | 튜토리얼은 난류 모형을 씀 |
| `icoFoam/elbow` | 상자 유동 + 몸, 또는 내부 유동 | 입구가 두 개인 2D 형상 |
| `icoFoam/cavityMappingTest` | 공동 | |

## 풀었지만 맞지 않음

| 튜토리얼 | 차이 | 원인 |
|---|---|---|
| `simpleFoam/squareBend` (180° 꺾인 관) | 압력 강하가 35 % 작다 (한계 10 %) | 매끈하게 굽은 벽에서 흐름이 늦게 떨어진다. 이 자리는 벽 옆 칸의 크기에 민감하다. OpenFOAM도 칸에 따라 값이 12 % 넘게 오르내린다 (2D 시험) |

## 안 됨 (기능이 빠짐)

만들 순서를 추천하는 대로 적었다.

| 빠진 기능 | 이 기능이 필요한 튜토리얼 | 수 |
|---|---|---|
| 1. 변하는 점성 (비뉴턴 유체) | `nonNewtonianIcoFoam/offsetCylinder` | 1 |
| 2. 다공질 저항 | `pisoFoam/laminar/porousBlockage`, `porousSimpleFoam/angledDuct`, `straightDuctImplicit` (뒤의 둘은 난류도 필요) | 3 |
| 3. 난류의 시간 변화, 상자 유동의 난류, 되풀이 경계 | `pimpleFoam/RAS/pitzDaily`, `simpleFoam/airFoil2D`, `pipeCyclic`. 풀어 볼 수 있는 긴 2D 관로: `backwardFacingStep2D`, `turbulentFlatPlate` | 5 |
| 4. 난류와 부력 함께 풀기 | `buoyantBoussinesqSimpleFoam/hotRoom`, `buoyantBoussinesqPimpleFoam/hotRoom`, `buoyantPimpleFoam/hotRoom`, `buoyantSimpleFoam/buoyantCavity`, `circuitBoardCooling` | 5 |
| 5. 압축성 유동 (충격파) | `rhoCentralFoam/shockTube`, `obliqueShock`, `forwardStep`, `wedge15Ma5` | 4 |
| 6. 부력이 있는 유체와 고체의 열전달, 복사 | `chtMultiRegionFoam/multiRegionHeater`, `buoyantSimpleFoam/hotRadiationRoom` | 2 |
| 7. 도는 영역 | `simpleFoam/mixerVessel2D`, `pimpleFoam/laminar/mixerVesselAMI2D` | 2 |
| 8. 90°가 아닌 접촉각, 흔들리는 수조 | `interFoam/laminar/capillaryRise`, `sloshingTank2D` | 2 |
| 9. 점탄성 유체 | `pimpleFoam/laminar/planarPoiseuille` | 1 |

3번과 4번은 난류를 맡은 작업 (작업 137)과 나눈다.

## 기준 자료 다시 만들기

```
apt-get install openfoam
benchmarks/openfoam/tutorials.sh /tmp/tutorials benchmarks/data/openfoam_tutorials
```

- 튜토리얼의 function object는 뺐다. OpenFOAM 1912의 Ubuntu 꾸러미는 그것을 켜면 멈춘다.
- `cavityClipped`와 `cavityGrade`는 앞 튜토리얼의 결과에서 시작하지 않고 멈춘 상태에서 시작했다. Re가 10이라 끝 시각에는 정상이다.
