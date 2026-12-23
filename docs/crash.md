# 충돌 해석 사용법 (`crash3d`)

각관이나 STEP 부품 (하나나 여러 개)이 벽이나 서로에게 부딪히는 문제를 푼다. Nuri가 격자와 입력을 만들고, 따로 설치한 바깥 솔버 **OpenCourant**를 실행하고, 결과를 읽어 검사한다. OpenCourant는 OpenRadioss를 이어받은 공개 솔버다.

## 1. OpenCourant 설치

Nuri에는 OpenCourant가 들어 있지 않다. 사용자가 직접 받는다.

1. <https://opencourant.org/downloads/> 또는 <https://github.com/OpenCourant/OpenCourant/releases>에서 자기 컴퓨터에 맞는 zip을 받는다. 이 연결은 `latest-20261011`의 Linux x86-64로 시험했다.
2. 내려받기 쪽에 적힌 SHA-256과 받은 파일의 값을 비교한다 (`sha256sum 파일.zip`).
3. 압축을 푼다. Linux에서는 `exec` 폴더의 파일에 실행 권한을 준다 (`chmod +x OpenCourant/exec/*`).
4. 환경 변수 `NURI_OPENCOURANT_PATH`에 그 폴더를 적는다. 케이스 파일의 `[solver] path`에 적어도 된다.

STEP 부품을 풀 때만 격자 프로그램 **Gmsh**도 설치한다. 각관 (`shape = "box_tube"`)에는 필요 없다.

1. Linux: `apt install gmsh`. 다른 컴퓨터: <https://gmsh.info>에서 받는다. 4.12.1로 시험했다.
2. `gmsh` 명령이 실행되지 않으면 환경 변수 `NURI_GMSH_PATH`나 케이스 파일의 `[mesh] gmsh_path`에 실행 파일의 경로를 적는다.

Windows용 파일 이름과 경로도 코드에 넣었지만, Windows에서는 아직 실행해 보지 않았다.

## 2. 실행

```
julia --project=. bin/nuri.jl run examples/crash3d/box_tube_impact.toml
julia --project=. bin/nuri.jl run examples/crash3d/step_tube_impact.toml
julia --project=. bin/nuri.jl run examples/crash3d/copper_rod_impact.toml
julia --project=. bin/nuri.jl run examples/crash3d/two_copper_rods.toml
julia --project=. bin/nuri.jl run examples/crash3d/hat_section_impact.toml
julia --project=. bin/nuri.jl run examples/crash3d/spot_weld_lap.toml
julia --project=. bin/nuri.jl run examples/crash3d/spot_welded_hat.toml
```

첫째는 각관, 둘째는 같은 각관의 STEP 파일 (셸), 셋째는 구리 막대의 STEP 파일 (솔리드)이다. 넷째는 구리 막대 두 개의 정면 충돌, 다섯째는 모자 모양 단면과 뚜껑 판을 붙인 부품이다. 여섯째는 점 용접한 겹친 두 판 (몇 초), 일곱째는 다섯째의 부품을 점 용접으로 이은 것이다.

## 3. 케이스 파일 (SI 단위)

| 표 | 키 |
|---|---|
| `[geometry]` | `shape = "box_tube"`, `width`, `height` (기본 `width`), `length`, `thickness`. 폭은 판 가운데 면 사이의 거리다. 또는 `step` (파일 하나. 입체 하나가 부품 하나다), `step_tolerance` |
| `[material]` | `density`, `youngs_modulus`, `poisson_ratio`, `yield_stress`, `hardening_coefficient`, `hardening_exponent`, `rate_coefficient`, `reference_strain_rate`, `failure_strain` |
| `[impact]` | `speed`, `mass` (관 뒤 끝에 단 질량), `friction` (기본 0.2), `end_time` (기본 `"auto"`). STEP 부품: `direction` (날아가는 방향, 기본 `[0, 0, -1]`), `mass`와 `mass_faces` (질량을 단 면의 번호. 둘 다 적거나 둘 다 뺀다), `wall` (기본 `true`. `false`면 벽이 없고 `end_time`을 숫자로 적는다) |
| `[mesh]` | `element_size` (기본 `"auto"`), `imperfection` (셸의 앞 끝에 넣는 처음 휨, 기본 두께의 0.2배). STEP 부품: `type` (`"auto"`, `"shell"`, `"solid"`), `gmsh_path` |
| `[solver]` | `program` (`"opencourant"`), `path`, `threads`, `precision` (`"double"` 또는 `"single"`) |
| `[output]` | `directory` (입력, 시간 기록 CSV, VTK 장면을 남길 폴더), `frames` (장면 수, 기본 30) |

**부품이 여러 개일 때** 더 쓰는 표:

| 표 | 키 |
|---|---|
| `[[part]]` | `solid` (입체의 번호나 이름)와, 그 부품만 바꿀 `name`, `speed`, `[part.material]`, `[part.mesh]`. 적지 않은 값은 위의 `[material]`, `[mesh]`, `[impact] speed`를 쓴다 |
| `[[contact]]` | `parts` (부품 이름 두 개), `type`: `"bonded"` (붙음), `"friction"` (밀고 미끄러짐), `"spot_weld"` (점 용접). 점 용접은 `diameter`, `points` 또는 `lines`와 `pitch`, `tension_strength`, `shear_strength` (N)도 쓴다 |

- `[[contact]]`에 적지 않은 쌍은, 처음 속도가 같고 맞닿아 있으면 붙인다. 붙인 쌍은 결과 글에 나온다.
- 붙지 않은 모든 쌍은 서로 부딪히고 미끄러진다. 마찰 계수는 `[impact] friction` 하나다.
- 붙임은 맞닿은 면 전체를 붙인다. 떨어지지 않는다. 점 용접한 부품을 이렇게 풀면 힘이 크게 나온다 (보고서 134).

**점 용접:**

- `points = [[x, y, z], ...]`은 용접점의 위치다. `lines = [[[x, y, z], [x, y, z]], ...]`과 `pitch`는 줄을 따라 고르게 놓는다. 단위는 m이고 좌표는 STEP 파일의 좌표다. 판의 표면 근처면 되고, 툴이 가운데 면으로 옮긴다.
- 용접점은 (N / `tension_strength`)² + (S / `shear_strength`)² ≥ 1이면 떨어진다. N은 두 판을 떼는 힘, S는 미끄러뜨리는 힘이다. 용접 시험의 값을 적는다. 적지 않은 힘으로는 떨어지지 않고, 결과 글에 "cannot fail"이라고 나온다.
- 셸로 푸는 얇은 판끼리만 이을 수 있다. 두 판이 맞닿지 않은 자리를 적으면 오류를 낸다.
- 한 쌍을 점 용접으로 적으면 그 쌍은 자동으로 붙이지 않는다.

- 질량을 단 면은 여러 부품에 걸쳐 고를 수 있다. 면 번호는 파일 전체의 번호다.

재료 식: σ_y = (A + B ε_pⁿ)(1 + C ln(ε̇/ε̇₀)). VTK 장면은 ParaView로 연다. 장면의 좌표는 벽 기준이다: 벽은 z = 0이고 부품은 −z로 움직인다.

면 번호는 `julia --project=. bin/nuri.jl faces 부품.step`으로 본다.

**STEP 부품에서 툴이 정하는 것** (결과 글에 값과 이유가 나온다):

- **셸인지 솔리드인지:** 판의 넓은 면이 전체 넓이의 80 % 이상이고 두께가 고르면 셸이다. 셸은 판 두께의 가운데 면에 놓인다. 판이 T자로 만나는 부품은 솔리드로 푼다.
- **요소 크기:** 셸은 접힘 하나에 12개, 솔리드는 가장 얇은 곳에 두 겹이다. 요소가 약 40,000개를 넘지 않게 키운다.
- **끝낼 시각:** 어림값까지 풀고, 부품이 아직 벽 쪽으로 움직이면 같은 길이를 이어 푼다 (최대 6번).

단 질량이 있으면 그 면은 강체가 되고 충돌 방향으로만 움직인다. 없으면 부품은 자유롭게 날아가 부딪힌다.

`[output] directory`가 없으면 임시 폴더에서 풀고 지운다. 같은 폴더에서 다시 풀면 앞 실행의 결과 파일을 지운다.

## 4. 결과를 믿어도 되는지 보는 법

툴은 다음을 검사하고, 넘으면 "경고"를 적는다: 전체 에너지 변화 1 %, 가짜 변형 모드와 접촉 에너지 5 %, 더한 질량 2 %, 해석을 끝낼 때 아직 찌그러지는 중, 충돌 방향 길이의 70 %를 넘는 찌그러짐.

경고가 없어도 답이 정확하다는 뜻은 아니다. 요소 크기를 줄여 한 번 더 풀고 찌그러진 거리를 비교한다. 이론식의 평균 힘은 어림값이다.

셸의 힘은 처음 휨에 크게 달라진다. 완전히 곧은 각관은 다른 모양으로 접혀 힘이 약 50 % 크게 나왔다 (보고서 131). 실제 부품의 휨을 모르면 `imperfection`을 바꿔 결과가 얼마나 달라지는지 본다.

**솔리드끼리 부딪히는 문제의 오차:** 이때는 눌린 요소가 계산을 멈추게 하므로 다른 요소 식을 쓴다. 구리 막대 시험에서 짧아진 길이가 비교 값보다 3 ~ 7 % 컸다 (보고서 132). 결과 글에 이 식을 썼다고 나온다.

## 5. 라이선스 (법률 자문이 아니다)

- **OpenCourant 본체:** AGPLv3다. Nuri는 이 프로그램을 따로 켜고 파일로만 주고받는다. 코드를 섞지 않으므로 Nuri 코드의 MIT 라이선스는 그대로라고 본다.
- **hm_reader, h3d:** OpenCourant 배포에 든 비공개 바이너리이고 Siemens 소유다. 배포의 `licenses/hm_reader_license.txt`는 "solely in connection with OpenRadioss software"로만 쓰도록 허락한다. 재배포를 허락하는 문구는 없다.
- **분명하지 않은 점:** 이 허락이 이어받은 OpenCourant에도 적용되는지 글에 나와 있지 않다. 회사 일이나 제품에 쓰기 전에 스스로 확인한다.
- **Gmsh:** GPL-2 이상이다. Nuri는 이 프로그램도 따로 켜고 파일로만 주고받는다.
- **하지 말 것:** OpenCourant, hm_reader, h3d, Gmsh 파일을 Nuri 저장소나 배포에 넣지 않는다. OpenCourant 저장소의 시험 모델 (CC BY-NC 4.0)도 넣지 않는다.

## 6. 아직 안 되는 것

- 판이 T자로 만나는 부품의 셸 격자. 솔리드로는 풀 수 있지만 얇으면 요소가 모자란다.
- 두께가 한 면 안에서 10 % 넘게 바뀌는 판의 셸 격자.
- 솔리드 부품의 점 용접, 용접 둘레의 약해진 재료, 변형 속도에 따라 달라지는 용접 강도, 부품마다 다른 날아가는 방향, 비스듬한 벽.
- 셸 판과 솔리드가 부딪히는 문제는 풀 수 있게 만들었지만 비교해 보지 않았다.
- MPI 병렬 (한 컴퓨터의 스레드만 쓴다).
