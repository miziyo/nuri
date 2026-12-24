# 197b 보고서: 여러 재료의 열전도와 열응력

명세 파일은 없다. 작업 197 다음으로 빠진 기능이다 (`docs/structural-tutorials.md`).

## 구현한 것

재료가 다른 부품의 열전도 (`heat3d_steady`, `heat3d_transient`):

- 부품마다 격자가 따로 있다. 칸이 서로 맞지 않아도 된다. 맞닿은 면에서 열이 넘어간다: k₁ ∂T₁/∂n = k₂ ∂T₂/∂n = (T₂ − T₁) / r.
- 열저항 r이 0이어도, 커도 같은 식 (Juntunen–Stenberg의 Nitsche 방법)으로 푼다. 코드: `packages/NuriHeat3D/src/heat_assembly.jl`.
- 맞닿은 면의 테두리를 정확히 자른다. 코드: `packages/NuriGrid3D/src/touching_region.jl`.
- 케이스: `[[part]]` (`name`, `[part.geometry]`, `[part.material]`, `[part.source]`, `[part.mesh]`), `[[contact]]` (`parts`, `conductance`), `[[boundary]] part`, `[[probe]] part`.
- `[[contact]]`를 적지 않은 쌍은 빈틈없이 붙은 것으로 본다. 결과의 결정 목록에 쌍마다 맞닿은 넓이를 적는다.
- 부품이 겹치거나, 열저항을 준 두 부품이 맞닿지 않으면 오류다.

열응력 (`solid3d_static`, `solid3d_modal`, `solid3d_contact`):

- `[temperature] heat_case = "열전도 케이스.toml"`, `reference` (응력이 없던 온도, K), `time` (비정상일 때, s). 열전도를 한 번 풀고 그 온도로 열 변형을 준다. 코드: `packages/NuriSolid3D/src/heat_case.jl`.
- 한 방향 연결이다. 변형이 온도를 바꾸는 효과는 없다.

케이스 검사는 새 키, 부품마다의 재료, 열전도 케이스의 경로와 솔버를 본다.

아직 안 되는 것: 부품이 여럿인 열전도의 3D 그림, 관심 값 (`[goal]`), 작은 특징 지우기, 면 전체의 자동 접촉 저항. 화면 (NuriScreen)에는 새 키가 없다.

## 테스트 결과

NuriCore, NuriGeometry, NuriGrid3D, NuriHeat3D, NuriSolid3D, NuriOperations, NuriCoupling3D의 시험과 정리 규칙 검사, 구조와 열전도의 기본 예제 벤치마크가 모두 통과했다. 저장소 전체 시험은 돌리지 않았다.

| 문제 | 비교한 것 | 차이 |
|---|---|---|
| 단면이 같은 두 막대, 열저항 0, 2e-4, 1e-2 m²K/W | q = ΔT / (L₁/k₁ + r + L₂/k₂) | 칸이 맞으면 1e-7, 맞지 않으면 1e-5 안 |
| 동심 원통 (k 50과 2), 열저항 0과 1e-3 | 해석해의 열 | 4.5e-4 → 1.0e-4 → 2.5e-5 (칸을 반씩, 2차) |
| 두꺼운 관의 열응력, 요소 20, 10, 5 mm | 해석해의 원둘레 응력 | 2.0 %, 0.78 %, 0.29 % |
| 구리와 인바를 붙인 띠 (FreeCAD `thermomech_bimetal`) | CalculiX의 처짐과 응력 | 0.06 % (처짐 5.6982 mm, 기준 5.6979 mm) |

속도 (띠 예제, 스레드 1개): Nuri 43 s (차이 0.06 %), CalculiX 10 s (거친 격자, 차이 0.11 %)와 56 s (가는 격자, 이것이 기준). 비슷한 정확도에서 **Nuri가 약 4배 느리다.** 길이 100 mm, 두께 1 mm인 띠를 정육면체 칸으로만 나누어서 열전도의 칸이 16만 개가 된다.

## 명세와 다른 점

없음 (명세 파일 없음).

## 겪은 문제

| 문제 | 원인 | 해결 |
|---|---|---|
| FreeCAD 파일의 처짐 7.15 mm와 맞지 않음 | 옛 설정의 값이 남아 있다 | 입력 파일을 CalculiX로 직접 풀어 기준으로 씀 (5.70 mm) |
| 칸보다 작은 맞닿은 면의 넓이가 작게 나옴 | 맞닿은 면에서는 상대 형상의 φ가 0이라 안과 밖을 가리지 못한다 | 상대 형상을 허용 틈만큼 키우거나, 두 거리의 합으로 테두리를 찾음 |
| 얇은 띠 (칸 16만 개)를 풀 때 메모리가 모자람 | 이음의 행렬을 적분점마다 따로 모았다 | 마주 본 요소마다 행렬 하나로 모음. 이음의 조립이 10 s 안에 끝난다 |
| 구조 요소의 적분점이 열전도 형상 밖에 있음 | 구조의 요소는 물체 밖으로 나간다 | 가장 가까운 표면의 온도를 쓴다 |

## 질문

없음.
