# CAD 모델 만들기

치수와 만드는 순서를 적은 모델 파일 (TOML)로 형상을 만든다. 결과는 STEP 파일이다. 면마다 이름이 있어서, 치수를 바꿔도 해석 케이스를 고치지 않는다.

## 1. 설치 (한 번)

형상은 공개 CAD 엔진 OpenCASCADE가 계산한다. 저장소에는 들어 있지 않다. Python 3.11 이상이 필요하고, 약 270 MB를 쓴다.

```
python3 -m venv nuri-cad
nuri-cad/bin/pip install cadquery-ocp-novtk==7.9.3.1.1
export NURI_CAD_PYTHON=$PWD/nuri-cad/bin/python
```

Windows에서는 `nuri-cad\Scripts\python.exe`를 `NURI_CAD_PYTHON`에 적는다. Windows 11 (Julia 1.13.5, Python 3.13.17)에서 화면 열기, STEP 보기, 새 CAD 모델 만들기, 치수 고치기를 확인했다.

에이전트를 연결할 때는 `NURI_CAD_PYTHON`을 정한 뒤 `nuri.jl connect`를 친다. 그러면 이 값이 에이전트 설정에 들어간다.

OpenCASCADE의 라이선스는 LGPL 2.1과 예외 조항이다. Nuri는 따로 켠 프로그램으로 부르고, 코드를 섞지 않는다.

## 2. 차례

화면에서 만드는 법은 `screen.md` "CAD 모델 만들기"에 있다. 아래는 명령으로 만드는 차례다.

1. `feature describe`로 쓸 수 있는 작업과 예제를 본다.
2. `model create`로 모델 파일을 쓴다. 편집기로 써도 된다.
3. `model build`로 STEP을 만든다. 부피와 크기가 뜻한 값인지 확인한다. `shape image`로 그림도 본다 (면마다 번호가 적힌 PNG, 뒤쪽은 `--view opposite`).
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
- 적은 순서대로 만든다. 첫 작업은 살을 더하는 `extrude`나 `revolve`, 또는 STEP을 가져오는 `import`다.
- 면 위의 좌표는 면의 모퉁이가 아니라 모델의 좌표다. 면의 법선이 z면 (x, y), y면 (x, z), x면 (y, z)를 적는다.

| 작업 | 하는 일 | 만드는 면의 이름 |
|---|---|---|
| `extrude` | 윤곽 (`lines`, `rectangle`, `circle`, `sketch`)을 곧게 밀어 더하거나 (`operation = "add"`) 파낸다 (`"cut"`) | `<id>.side.<선 id>`, `<id>.start`, `<id>.end` |
| `revolve` | 윤곽을 스케치 평면 안의 축 (`axis`) 둘레로 `angle`도만큼 돌린다. 더하거나 파낸다 | `<id>.side.<선 id>`, 360도가 아니면 `<id>.start`, `<id>.end` |
| `hole` | 면에 둥근 구멍을 뚫는다 | `<id>.<순서>.wall`, `<id>.<순서>.floor` |
| `fillet`, `chamfer` | 모서리를 둥글게 하거나 비스듬히 깎는다. 모서리는 두 면 (`between`)이나 한 면의 둘레 (`around`)로 고른다 | `<id>.<순서>.face`, `<id>.corner` |
| `shell` | `open`의 면을 없애고 속을 파내어 두께 `thickness`의 벽만 남긴다 | `<id>.inner.<바깥 면의 이름>`, `<id>.rim` |
| `pattern` | 앞 작업 (`features`)을 곧게 (`move`) 또는 축 둘레로 (`axis`) 되풀이한다 | `<id>.<순서>.<원래 이름>`. 순서는 2부터다 |
| `import` | STEP 파일을 가져온다. 첫 작업으로만 쓴다 (아래 "가져온 STEP 고치기") | `<id>.<면 번호>` |
| `remove` | 면 (`faces`)을 지우고 둘레의 면을 늘려 메운다. 구멍, 홈, 둥글기를 없앤다 | 없다 |
| `mirror` | 앞 작업 (`features`)을 거울에 비춰 더한다. `features`가 없으면 형상 전체를 비춘다 | `<id>.<원래 이름>` |

`pattern`과 `mirror`의 `features`에는 둥글기, 모따기, 껍질을 적을 수 없다. 먼저 되풀이하고 그다음에 둥글게 한다. 형상 전체를 비추면 둥글기도 함께 비춘다.

각도는 도로 적고 단위를 붙이지 않는다. 도는 방향은 축의 + 방향에 대한 오른손 방향이다.

예제는 `examples/cad/`에 있다. 키의 전체 목록은 `feature describe`가 보여 준다.

### 가져온 STEP 고치기

다른 CAD 프로그램이 만든 STEP에 구멍을 뚫고, 살을 더하고, 구멍을 메운다. 원본 파일은 바뀌지 않는다. 화면에서는 STEP을 열고 "이 부품 고치기"를 누른다. 예제: `examples/cad/changed_plate.toml`.

```toml
[[feature]]
id = "plate"
type = "import"
step = "examples/step/plate_hole.step"   # 프로젝트 폴더에서 본 경로

[[feature]]
id = "close"
type = "remove"                          # 구멍의 벽을 지우면 구멍이 메워진다
faces = ["plate.7"]
```

- 면 이름은 `<id>.<면 번호>`다. 번호는 화면과 명령 `nuri.jl faces <파일>`에 나오는 것과 같다.
- STEP에는 만든 순서와 치수가 없다. 그래서 가져온 형상의 치수를 바꿀 수는 없다. 면을 지우고 새로 만든다.
- 다시 내보낸 STEP에서는 면 번호가 바뀔 수 있다. 그때는 이름이 맞는지 다시 확인한다.
- 엔진과 Nuri가 STEP을 다르게 읽으면 고치지 않고 오류를 낸다. 저장소의 STEP 33개 가운데 30개를 읽었다. 읽지 못한 것은 거울 배치를 쓴 조립품, 뚫린 구, 속이 빈 면 묶음이다.
- 모델 파일의 이름은 STEP과 달라야 한다. 이름이 같으면 결과가 원본을 덮어쓰므로 오류를 낸다.

### 스케치

좌표를 하나씩 계산하지 않고, 대충 그린 뒤 조건과 치수로 크기를 정한다. 화면에서는 마우스로 그린다 (`screen.md` "스케치 그리기"). 예제: `examples/cad/rocker.toml`.

```toml
[feature.sketch]
points = { a = [0, 0], b = ["50 mm", "2 mm"], c = ["48 mm", "30 mm"] }   # 그린 자리 (대충)
edges = [
  { id = "low", from = "a", to = "b" },
  { id = "right", from = "b", to = "c" },
  { id = "bend", from = "c", to = "a", center = "m" },                    # center가 있으면 시계 반대 방향의 원호
]
circles = [{ id = "bore", center = "m", radius = "4 mm" }]                # 안쪽의 닫힌 윤곽은 구멍
rules = [
  { rule = "horizontal", of = ["low"] },
  { rule = "length", of = ["low"], value = "span / 2" },                  # 치수 이름과 식을 쓴다
]
```

- 점마다 윤곽의 변이 꼭 두 개 만난다. 조건에만 쓰는 변에는 `helper = true`를 적는다.
- 조건이 모자라도 만든다. 그린 자리에서 가장 조금 움직인 답을 쓴다. 남은 자유도는 `sketch solve`가 알려 준다.
- 조건이 서로 맞지 않으면 몇 번째 조건이 문제인지 알려 준다.
- 조건의 목록은 `feature describe`의 `sketch_rules`에 있다: `horizontal`, `vertical`, `parallel`, `perpendicular`, `equal`, `tangent`, `on`, `midpoint`, `symmetric`, `fixed`, `x`, `y`, `length`, `distance`, `x_distance`, `y_distance`, `radius`, `diameter`, `angle`.
- 거리와 각은 그린 쪽을 따른다. 점이 선의 왼쪽에 있으면 왼쪽에 남는다.

## 4. 면 이름

- 홈이 면을 둘로 나누면 두 조각이 같은 이름을 쓴다. 조건은 두 조각에 모두 걸린다.
- 이름의 면이 없으면 오류를 낸다. 비슷한 면을 짐작해서 고르지 않는다.
- `at`이나 `between`의 순서를 바꾸면 이름의 번호도 바뀐다. 새 구멍은 목록의 끝에 더한다.
- STEP을 쓴 뒤 Nuri가 다시 읽어, 면마다 이름, 넓이, 중심이 엔진의 값과 같은지 확인한다. 다르면 파일을 남기지 않고 오류를 낸다.

## 5. 아직 안 되는 것

- 조립품 만들기, 가져온 STEP의 치수 바꾸기.
- 비스듬한 면이나 굽은 면 위의 스케치와 구멍.
