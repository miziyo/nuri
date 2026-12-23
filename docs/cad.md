# CAD 모델 만들기

치수와 만드는 순서를 적은 모델 파일 (TOML)로 형상을 만든다. 결과는 STEP 파일이다. 면마다 이름이 있어서, 치수를 바꿔도 해석 케이스를 고치지 않는다.

## 1. 설치 (한 번)

형상은 공개 CAD 엔진 OpenCASCADE가 계산한다. 저장소에는 들어 있지 않다. Python 3.11 이상이 필요하고, 약 270 MB를 쓴다.

```
python3 -m venv nuri-cad
nuri-cad/bin/pip install cadquery-ocp-novtk==7.9.3.1.1
export NURI_CAD_PYTHON=$PWD/nuri-cad/bin/python
```

Windows에서는 `nuri-cad\Scripts\python.exe`를 `NURI_CAD_PYTHON`에 적는다. Windows에서는 아직 실행해 보지 않았다.

OpenCASCADE의 라이선스는 LGPL 2.1과 예외 조항이다. Nuri는 따로 켠 프로그램으로 부르고, 코드를 섞지 않는다.

## 2. 차례

1. `feature describe`로 쓸 수 있는 작업과 예제를 본다.
2. `model create`로 모델 파일을 쓴다. 편집기로 써도 된다.
3. `model build`로 STEP을 만든다. 부피와 크기가 뜻한 값인지 확인한다.
4. 답에 나온 면 이름으로 해석 케이스를 쓴다: `faces = ["bolt.1.wall"]`.
5. 치수를 바꾸려면 `parameter set`, 그다음 `model build`를 부른다. 케이스는 그대로 다시 푼다.

```
julia --project=. bin/nuri.jl model build examples/cad/bracket.toml
julia --project=. bin/nuri.jl run examples/solid3d/bracket_load.toml
julia --project=. bin/nuri.jl parameter set examples/cad/bracket.toml length "100 mm"
julia --project=. bin/nuri.jl model build examples/cad/bracket.toml
julia --project=. bin/nuri.jl run examples/solid3d/bracket_load.toml
```

케이스는 STEP 파일을 읽는다. `model build`를 다시 부르지 않으면 앞의 형상을 푼다.

## 3. 모델 파일

```toml
[model]
name = "plate"

[parameters]
length = "80 mm"
thickness = "8 mm"

[[feature]]
id = "body"
type = "extrude"
plane = "xy"
rectangle = { corner = [0, 0], size = ["length", "50 mm"] }
distance = "thickness"

[[feature]]
id = "bolt"
type = "hole"
face = "body.end"
at = [["length / 4", "25 mm"], ["3 * length / 4", "25 mm"]]
diameter = "9 mm"
```

- 길이에는 단위를 꼭 쓴다: `mm`, `cm`, `m`, `um`, `in`. 0에는 없어도 된다. 해석 케이스는 SI 단위다.
- 식에는 치수 이름과 `+ - * / ( )`를 쓴다.
- 적은 순서대로 만든다. 첫 작업은 살을 더하는 `extrude`다.
- 면 위의 좌표는 면의 모퉁이가 아니라 모델의 좌표다. 면의 법선이 z면 (x, y), y면 (x, z), x면 (y, z)를 적는다.

| 작업 | 하는 일 | 만드는 면의 이름 |
|---|---|---|
| `extrude` | 윤곽 (`lines`, `rectangle`, `circle`)을 곧게 밀어 더하거나 (`operation = "add"`) 파낸다 (`"cut"`) | `<id>.side.<선 id>`, `<id>.start`, `<id>.end` |
| `hole` | 면에 둥근 구멍을 뚫는다 | `<id>.<순서>.wall`, `<id>.<순서>.floor` |
| `fillet`, `chamfer` | 모서리를 둥글게 하거나 비스듬히 깎는다. 모서리는 두 면 (`between`)이나 한 면의 둘레 (`around`)로 고른다 | `<id>.<순서>.face`, `<id>.corner` |

예제는 `examples/cad/`에 다섯 개 있다. 키의 전체 목록은 `feature describe`가 보여 준다.

## 4. 면 이름

- 홈이 면을 둘로 나누면 두 조각이 같은 이름을 쓴다. 조건은 두 조각에 모두 걸린다.
- 이름의 면이 없으면 오류를 낸다. 비슷한 면을 짐작해서 고르지 않는다.
- `at`이나 `between`의 순서를 바꾸면 이름의 번호도 바뀐다. 새 구멍은 목록의 끝에 더한다.
- STEP을 쓴 뒤 Nuri가 다시 읽어, 면마다 이름, 넓이, 중심이 엔진의 값과 같은지 확인한다. 다르면 파일을 남기지 않고 오류를 낸다.

## 5. 아직 안 되는 것

- 회전, 껍질, 반복, 대칭, 조립품, 가져온 STEP 고치기.
- 비스듬한 면이나 굽은 면 위의 스케치와 구멍.
- 스케치의 구속 조건 (평행, 접함). 점의 좌표를 식으로 적는다.
- 그림과 화면.
