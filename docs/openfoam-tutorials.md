# OpenFOAM 기본 열유체 튜토리얼을 Nuri로 풀기 (2026-12-24)

- **목표 (사용자, 2026-12-24):** OpenFOAM의 기본적인 열유체 튜토리얼은 Nuri가 모두 풀 수 있어야 한다.
- 튜토리얼은 OpenFOAM 1912 (`openfoam-examples` 꾸러미)의 것이다. 이름은 그 폴더의 이름이다.
- 기본에서 뺀 것: 연소, 입자, 겹친 격자 (overset), 설계 최적화 (adjoint), 금융, 전자기, 구조, 격자 만들기 예제.
- **"맞음"은 실제로 풀어 OpenFOAM과 비교하고 벤치마크로 남긴 것만 적는다.** 기능이 있어도 풀지 않았으면 "아직 풀지 않음"이다.

| 상태 | 수 |
|---|---|
| 맞음 | 8 |
| 아직 풀지 않음 (기능은 있다고 봄) | 8 |
| 안 됨 (기능이 빠짐) | 26 |

## 맞음

벤치마크: `benchmarks/long_openfoam_tutorials.jl`. 케이스: `examples/openfoam_tutorials/`. "가는 OpenFOAM"은 튜토리얼의 칸을 방향마다 2~4배로 나눈 풀이다.

| 튜토리얼 | 내용 | 가는 OpenFOAM과의 차이 | 참고: 튜토리얼 그대로의 거친 풀이와의 차이 |
|---|---|---|---|
| `icoFoam/cavity/cavity` | 뚜껑이 미끄러지는 공동, Re 10 | 속도 1.2 % (뚜껑 양 끝 1 cm는 뺌) | 3.2 % |
| `icoFoam/cavity/cavityGrade` | 같은 공동, 벽 쪽이 가는 격자 | `cavity`와 같은 문제 | 1.4 % |
| `icoFoam/cavity/cavityClipped` | 모서리를 막은 공동 | 속도 1.6 % | 3.4 % |
| `buoyantBoussinesqPimpleFoam/BenardCells` | 아래를 데운 층의 자연 대류 | 열전달 0.3 %, 가장 큰 속도 0.2 % (높이에 칸 32개). 칸 16개에서는 3.4 %, 1.6 % | 거친 풀이의 열전달은 가는 풀이와 9 % 다름 |
| `interFoam/laminar/damBreak` | 물기둥이 무너져 턱에 부딪힘 | 물 자리 5.0 % (0.2초), 13.5 % (0.4초). 앞끝 3 mm, 0.6 mm | 6.9 %, 24.7 % |
| `interFoam/laminar/damBreakWithObstacle` | 3D 물기둥이 무너져 상자에 부딪힘. 옆면 하나는 열려 있다 | 물 자리 3.2 % (0.2초), 7.0 % (0.4초) (칸 32³) | 3.5 %, 10.3 % |
| `nonNewtonianIcoFoam/offsetCylinder` | 빨리 변형될수록 점성이 커지는 유체가 원기둥을 지남 | 속도 4.9 % (원기둥에서 0.2 m 안은 뺌), 압력 강하 −10 % (칸 0.125 m, 원기둥 반지름에 8개) | 5.3 %, −8 % |
| `pisoFoam/laminar/porousBlockage` | 다공질 네모 뒤에서 떨어지는 소용돌이 | 진동수 +1.6 %, 평균 속도 3.4 %, 흔들리는 크기 −8.4 % (튜토리얼과 같은 칸) | +5.8 %, 3.4 %, +4.8 % |

`damBreakWithObstacle`은 0.4초까지만 비교했다 (튜토리얼은 2초까지). 튜토리얼은 격자를 저절로 나누지만, 기준은 고른 격자 (32³, 64³)로 풀었다.
Nuri도 64³으로 풀어 칸마다 비교하면 2.8 %, 9.2 %다.

`BenardCells`는 정상 해가 하나가 아니다. OpenFOAM에서는 소용돌이가 12개, Nuri의 자동 설정에서는 13개가 된다.
위의 비교는 Nuri도 12개로 시작하게 한 것이다.

`offsetCylinder`의 "가는 OpenFOAM"은 칸을 2배로만 나눴다. 이 풀이 프로그램은 칸을 3배로 나누면 시간 간격을 125분의 1로 줄여도 발산했다.
`porousBlockage`는 흐름이 대칭이라 그대로 두면 소용돌이가 늦게 자란다. 비교에서는 Nuri의 처음 속도에 작은 흔들림을 넣었다.

## 아직 풀지 않음 (기능은 있다고 봄)

| 튜토리얼 | 쓸 기능 | 확인할 것 |
|---|---|---|
| `laplacianFoam/flange` | 3D 비정상 열전도 (NuriHeat3D) | 형상을 격자 파일에서 꺼내야 함 |
| `interFoam/laminar/waves/stokesI`, `stokesII` | 파도 만들기와 흡수 | 얕은 물의 파도 모양 |
| `interFoam/RAS/floatingObject` | 떠 있는 몸 | 튜토리얼은 난류 모형을 씀 |
| `interFoam/RAS/weirOverflow` | 유입과 유출 | 튜토리얼은 난류 모형을 씀 |
| `simpleFoam/squareBend` | 내부 유동의 난류 | 유입 조건 |
| `icoFoam/elbow` | 상자 유동 + 몸, 또는 내부 유동 | 입구가 두 개인 2D 형상 |
| `icoFoam/cavityMappingTest` | 공동 | |

## 안 됨 (기능이 빠짐)

만들 순서를 추천하는 대로 적었다.

| 빠진 기능 | 이 기능이 필요한 튜토리얼 | 수 |
|---|---|---|
| 1. 난류와 다공질 저항 함께 풀기 | `porousSimpleFoam/angledDuct`, `straightDuctImplicit` (다공질 저항은 있다) | 2 |
| 2. 상자 유동의 난류 (정상과 비정상)와 2D 관로 | `simpleFoam/pitzDaily`, `pimpleFoam/RAS/pitzDaily`, `pisoFoam/RAS/cavity`, `simpleFoam/backwardFacingStep2D`, `airFoil2D`, `turbulentFlatPlate`, `pipeCyclic`, `pimpleFoam/RAS/TJunction` | 8 |
| 3. 난류와 부력 함께 풀기 | `buoyantBoussinesqSimpleFoam/hotRoom`, `buoyantBoussinesqPimpleFoam/hotRoom`, `buoyantPimpleFoam/hotRoom`, `buoyantSimpleFoam/buoyantCavity`, `circuitBoardCooling` | 5 |
| 4. 압축성 유동 (충격파) | `rhoCentralFoam/shockTube`, `obliqueShock`, `forwardStep`, `wedge15Ma5` | 4 |
| 5. 부력이 있는 유체와 고체의 열전달, 복사 | `chtMultiRegionFoam/multiRegionHeater`, `buoyantSimpleFoam/hotRadiationRoom` | 2 |
| 6. 도는 영역 | `simpleFoam/mixerVessel2D`, `pimpleFoam/laminar/mixerVesselAMI2D` | 2 |
| 7. 90°가 아닌 접촉각, 흔들리는 수조 | `interFoam/laminar/capillaryRise`, `sloshingTank2D` | 2 |
| 8. 점탄성 유체 | `pimpleFoam/laminar/planarPoiseuille` | 1 |

1~3번과 `simpleFoam/squareBend`는 난류를 맡은 작업 (작업 196)이 한다.

## 기준 자료 다시 만들기

```
apt-get install openfoam
benchmarks/openfoam/tutorials.sh /tmp/tutorials benchmarks/data/openfoam_tutorials
```

- 튜토리얼의 function object는 뺐다. OpenFOAM 1912의 Ubuntu 꾸러미는 그것을 켜면 멈춘다.
- `cavityClipped`와 `cavityGrade`는 앞 튜토리얼의 결과에서 시작하지 않고 멈춘 상태에서 시작했다. Re가 10이라 끝 시각에는 정상이다.
