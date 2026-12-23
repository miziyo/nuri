# 충돌 해석 사용법 (`crash3d`)

얇은 각관이 벽에 부딪혀 접히는 문제를 푼다. Nuri가 격자와 입력을 만들고, 따로 설치한 바깥 솔버 **OpenCourant**를 실행하고, 결과를 읽어 검사한다. OpenCourant는 OpenRadioss를 이어받은 공개 솔버다.

## 1. OpenCourant 설치

Nuri에는 OpenCourant가 들어 있지 않다. 사용자가 직접 받는다.

1. <https://opencourant.org/downloads/> 또는 <https://github.com/OpenCourant/OpenCourant/releases>에서 자기 컴퓨터에 맞는 zip을 받는다. 이 연결은 `latest-20261011`의 Linux x86-64로 시험했다.
2. 내려받기 쪽에 적힌 SHA-256과 받은 파일의 값을 비교한다 (`sha256sum 파일.zip`).
3. 압축을 푼다. Linux에서는 `exec` 폴더의 파일에 실행 권한을 준다 (`chmod +x OpenCourant/exec/*`).
4. 환경 변수 `NURI_OPENCOURANT_PATH`에 그 폴더를 적는다. 케이스 파일의 `[solver] path`에 적어도 된다.

Windows용 파일 이름과 경로도 코드에 넣었지만, Windows에서는 아직 실행해 보지 않았다.

## 2. 실행

```
julia --project=. bin/nuri.jl run examples/crash3d/box_tube_impact.toml
```

## 3. 케이스 파일 (SI 단위)

| 표 | 키 |
|---|---|
| `[geometry]` | `shape = "box_tube"`, `width`, `height` (기본 `width`), `length`, `thickness`. 폭은 판 가운데 면 사이의 거리다. |
| `[material]` | `density`, `youngs_modulus`, `poisson_ratio`, `yield_stress`, `hardening_coefficient`, `hardening_exponent`, `rate_coefficient`, `reference_strain_rate`, `failure_strain` |
| `[impact]` | `speed`, `mass` (관 뒤 끝에 단 질량), `friction` (기본 0.2), `end_time` (기본 `"auto"`) |
| `[mesh]` | `element_size` (기본 `"auto"`), `imperfection` (앞 끝의 처음 휨, 기본 두께의 0.2배) |
| `[solver]` | `program` (`"opencourant"`), `path`, `threads`, `precision` (`"double"` 또는 `"single"`) |
| `[output]` | `directory` (입력, 시간 기록 CSV, VTK 장면을 남길 폴더), `frames` (장면 수, 기본 30) |

재료 식: σ_y = (A + B ε_pⁿ)(1 + C ln(ε̇/ε̇₀)). VTK 장면은 ParaView로 연다.

`[output] directory`가 없으면 임시 폴더에서 풀고 지운다. 같은 폴더에서 다시 풀면 앞 실행의 결과 파일을 지운다.

## 4. 결과를 믿어도 되는지 보는 법

툴은 다음을 검사하고, 넘으면 "경고"를 적는다: 전체 에너지 변화 1 %, 가짜 변형 모드와 접촉 에너지 5 %, 더한 질량 2 %, 해석을 끝낼 때 아직 찌그러지는 중, 관 길이의 70 %를 넘는 찌그러짐.

경고가 없어도 답이 정확하다는 뜻은 아니다. 요소 크기를 줄여 한 번 더 풀고 찌그러진 거리를 비교한다. 이론식의 평균 힘은 어림값이다.

## 5. 라이선스 (법률 자문이 아니다)

- **OpenCourant 본체:** AGPLv3다. Nuri는 이 프로그램을 따로 켜고 파일로만 주고받는다. 코드를 섞지 않으므로 Nuri 코드의 MIT 라이선스는 그대로라고 본다.
- **hm_reader, h3d:** OpenCourant 배포에 든 비공개 바이너리이고 Siemens 소유다. 배포의 `licenses/hm_reader_license.txt`는 "solely in connection with OpenRadioss software"로만 쓰도록 허락한다. 재배포를 허락하는 문구는 없다.
- **분명하지 않은 점:** 이 허락이 이어받은 OpenCourant에도 적용되는지 글에 나와 있지 않다. 회사 일이나 제품에 쓰기 전에 스스로 확인한다.
- **하지 말 것:** OpenCourant, hm_reader, h3d 파일을 Nuri 저장소나 배포에 넣지 않는다. OpenCourant 저장소의 시험 모델 (CC BY-NC 4.0)도 넣지 않는다.

## 6. 아직 안 되는 것

- 각관이 아닌 형상 (STEP 부품). 충돌용 격자를 만드는 기능이 필요하다.
- 여러 부품, 움직이는 두 물체의 충돌, 비스듬한 벽.
- MPI 병렬 (한 컴퓨터의 스레드만 쓴다).
