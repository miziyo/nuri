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
- 식에는 치수 이름과 `+ - * / ( )`, 함수 `sin cos tan asin acos atan`과 `sqrt`를 쓴다. 각도는 도다. `sqrt`는 넓이를 길이로 바꾼다: `sqrt(a * a + b * b)`.
- 적은 순서대로 만든다. 첫 입체는 살을 더하는 `extrude`, `revolve`, `loft`, 또는 STEP을 가져오는 `import`가 만든다. 그 앞에는 `sketch`와 `plane`만 둘 수 있다. `sweep`도 첫 입체를 만든다.
- 작업이 없거나 스케치만 있는 모델도 된다. 입체가 없으므로 `model build`는 `no_shape` 오류를 낸다.
- 면 위의 좌표는 면의 모퉁이가 아니라 모델의 좌표다. 면의 법선이 z면 (x, y), y면 (x, z), x면 (y, z)를 적는다. 비스듬한 면은 아래 "비스듬한 면"을 본다.

| 작업 | 하는 일 | 만드는 면의 이름 |
|---|---|---|
| `sketch` | 평면이나 면 위에 윤곽 (`sketch`, `lines`, `rectangle`, `circle`, `ellipse`)을 그려 둔다. 입체를 만들지 않는다. 뒤의 작업이 `profile`, `profiles`, `path`로 쓴다 | 없다 |
| `plane` | 기울이거나 띄운 기준 평면을 만든다. 뒤의 작업이 `face`에 이 이름을 적는다 (아래 "기울인 평면") | 없다 |
| `extrude` | 윤곽 (`profile`, `lines`, `rectangle`, `circle`, `ellipse`, `sketch`)을 곧게 밀어 더하거나 (`operation = "add"`) 파낸다 (`"cut"`). `"common"`은 겹친 곳만 남긴다. `outline`에 면을 적으면 그 면의 테두리를 그대로 민다. `twist` (도)는 밀면서 돌린다. 만나는 데까지 밀거나 윤곽을 띄울 수도 있다 (아래 "어디까지 밀까") | `<id>.side.<선 id>`, `<id>.start`, `<id>.end` |
| `revolve` | 윤곽을 스케치 평면 안의 축 (`axis`) 둘레로 `angle`도만큼 돌린다. 더하거나 파낸다 | `<id>.side.<선 id>`, 360도가 아니면 `<id>.start`, `<id>.end` |
| `loft` | 스케치 둘 이상 (`profiles`)의 윤곽을 차례로 이어 더하거나 파낸다. `smooth = true`이면 매끈한 곡면으로 잇는다. 구멍이 없고 변의 수가 같아야 한다 | `<id>.side.<첫 스케치의 선 id>`, `<id>.start`, `<id>.end` |
| `sweep` | 스케치 (`profile`)를 길을 따라 민다. 길은 다른 스케치 (`path`)나 나선 (`helix`)이다 (아래 "길을 따라 밀기") | `<id>.side.<선 id>`, `<id>.start`, `<id>.end` |
| `hole` | 면에 둥근 구멍을 뚫는다. 볼트 머리 자리 (`counterbore`, `counterbore_depth`)나 접시머리 자리 (`countersink`, `countersink_angle`)도 판다 | `<id>.<순서>.wall`, `<id>.<순서>.floor`, `<id>.<순서>.seat`, `<id>.<순서>.seat_floor`, `<id>.<순서>.sink` |
| `fillet`, `chamfer` | 모서리를 둥글게 하거나 비스듬히 깎는다. 모서리는 두 면 (`between`)이나 한 면의 둘레 (`around`)로 고른다 | `<id>.<순서>.face`, `<id>.corner` |
| `draft` | 면 (`faces`)을 `angle`도만큼 기울인다. 중립면 (`from`)에서는 크기가 그대로다. 멀어질수록 가늘어진다 | 원래 이름을 쓴다 |
| `shell` | `open`의 면을 없애고 속을 파내어 두께 `thickness`의 벽만 남긴다. `open`이 없으면 속이 빈 닫힌 입체다. `side = "outside"`는 바깥에 벽을 두른다. `corners = "round"`는 벌어지는 모서리를 둥글게 잇는다 | `<id>.inner.<바깥 면의 이름>` (바깥 벽은 `<id>.outer.<이름>`), `<id>.rim`, `<id>.corner` |
| `text` | 평면이나 평평한 면에 글자를 도드라지게 하거나 (`"add"`) 새긴다 (`"cut"`) | `<id>.side`, `<id>.start`, `<id>.end` |
| `split` | 평면 (`plane`과 `offset`)이나 평평한 면 (`face`)으로 잘라 한쪽만 남긴다. 남길 쪽은 `keep`이다 (`plane`은 `"positive"`가 기본값, `face`는 `"inward"`가 기본값) | `<id>.face` (자른 면) |
| `inner_space` | 관의 열린 끝을 막고, 살 대신 유체가 채우는 속 공간을 형상으로 삼는다 (아래 "관의 속 공간") | `<id>.open.<순서>`. 벽은 원래 이름이다 |
| `pattern` | 앞 작업 (`features`)을 곧게 (`move`) 또는 축 둘레로 (`axis`) 되풀이한다 | `<id>.<순서>.<원래 이름>`. 순서는 2부터다 |
| `import` | STEP 파일을 가져온다. 첫 작업으로만 쓴다 (아래 "가져온 STEP 고치기") | `<id>.<면 번호>` |
| `remove` | 면 (`faces`)을 지우고 둘레의 면을 늘려 메운다. 구멍, 홈, 둥글기를 없앤다 | 없다 |
| `mirror` | 앞 작업 (`features`)을 거울에 비춰 더한다. 거울은 `plane`이나 평평한 면 (`face`)이다. `features`가 없으면 형상 전체를 비춘다 | `<id>.<원래 이름>` |

`pattern`과 `mirror`의 `features`에 둥글기 (`fillet`)와 모따기 (`chamfer`)도 적을 수 있다. 그 모서리를 만든 작업을 함께 적는다: `features = ["boss", "foot"]`. 복사한 자리마다 같은 모서리를 다시 둥글게 한다. 빼기 기울기와 껍질은 적을 수 없다. 형상 전체를 비추면 모두 함께 비춘다.

벽보다 작은 둥글기가 있는 형상에 껍질을 만들면 `step_check` 오류가 날 수 있다. 안쪽에서 그 둥글기가 없어지기 때문이다. `shell`에 `corners = "round"`를 적는다. 예: `examples/cad/tutorials/solidworks/tutor1.toml`.

### 구멍의 자리

`hole`은 `at`과 `inset` 가운데 하나를 꼭 쓴다.

- `at = [["10 mm", "10 mm"], ...]`: 구멍의 중심을 적는다.
- `inset = "5 mm"`: 면의 바깥 테두리를 그만큼 안으로 띄우고, 그 윤곽의 모퉁이마다 구멍을 뚫는다. 순서는 왼쪽 아래의 모퉁이부터 시계 반대 방향이다. 면의 크기를 바꾸면 구멍도 따라간다.
- 둥글게 이어진 자리는 모퉁이가 아니다. 모퉁이의 둥글기가 `inset`보다 크면 거기에는 구멍이 없다.
- 예: `examples/cad/tutorials/cadquery/counterbore.toml`.

### 어디까지 밀까

`extrude`는 `distance`와 `until` 가운데 하나를 꼭 쓴다.

| 적는 것 | 미는 데 |
|---|---|
| `distance = "20 mm"` | 그 길이만큼 |
| `distance = "next"` | 다음 면을 만날 때까지. 살을 더할 때는 빈 곳을 채우고, 파낼 때는 처음 만나는 살만 뚫는다. 굽은 면이어도 된다 |
| `until = "rod.side.round"` | 고른 면까지. `plane` 작업의 id도 된다. 평평한 면은 끝없이 넓혀서 본다. 굽은 면은 윤곽 전체와 만나야 한다 |
| `distance = "through"` | 파낼 때 끝까지 |

- 윤곽의 일부만 면을 만나면 `not_reached` 오류를 낸다. 어디까지인지 짐작하지 않는다.
- `widen = "2 mm"`는 윤곽을 바깥으로 띄운다. 음수이면 안으로 줄인다. 윤곽 안의 구멍은 반대로 바뀐다. 모퉁이는 둥글게 잇는다. `widen_corners = "sharp"`이면 뾰족하게 잇는다.
- `band = "2 mm"`는 윤곽의 바깥 테두리를 따라 도는 그 폭의 띠만 민다. 띠는 테두리의 안쪽이다. 음수이면 바깥쪽이다. 구멍은 보지 않는다. `outline`과 함께 쓰면 면의 가장자리에 턱을 파거나 두른다. `widen`을 함께 쓰면 먼저 띄우고, 그 테두리에 띠를 만든다. `widen_corners`는 띠에도 쓴다.
- 띠의 옆면 가운데 하나는 테두리의 이름을 그대로 쓴다. 띄워서 생긴 옆면의 이름에는 앞에 `band.`이 붙는다 (보기: `lip.side.band.body.side.left`).
- 예제: `examples/cad/tutorials/`의 `build123d_intro/ex36_until_next.toml`, `cadquery/until_face.toml`, `build123d_intro/ex25_offset_outlines.toml`, `cadquery/split.toml`, `solidworks/tutor2.toml` (`band`).

각도는 도로 적고 단위를 붙이지 않는다. 도는 방향은 축의 + 방향에 대한 오른손 방향이다.

예제는 `examples/cad/`에 있다. 다른 CAD의 튜토리얼을 따라 만든 모델 약 120개는 `examples/cad/tutorials/`에 있다. 목록과 비교 결과는 `cad-tutorials.md`에 있다. 키의 전체 목록은 `feature describe`가 보여 준다.

### 관의 속 공간

관 속 흐름 해석은 유체가 채우는 공간의 형상을 받는다. `inner_space`는 관의 형상에서 그 공간을 만든다.

```toml
[[feature]]
id = "part"
type = "import"
step = "examples/step/pipe_wall.step"

[[feature]]
id = "space"
type = "inner_space"
# openings = ["part.1", "part.2"]   # 통로가 끝나는 평평한 면. 적지 않으면 스스로 찾는다
```

- 끝 면 안의 구멍을 평평하게 막는다. 끝 면은 평평해야 한다. 굽은 옆면에 뚫린 구멍은 막지 못한다.
- `openings`가 없으면 끝이 둘 이상인 통로 가운데 부피가 가장 큰 것을 고른다. 볼트 구멍이 있는 원판도 된다. 통로 안의 턱은 끝으로 보지 않는다.
- 다른 통로를 원하거나 끝이 하나인 공간이면 `openings`에 끝 면을 모두 적는다.
- 막은 면의 이름은 `space.open.1`, `space.open.2`다. 해석의 `[[port]]`에 이 이름을 쓴다.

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

### 작업의 이력

작업은 지우지 않고도 빼 볼 수 있다. 작업을 끄거나, 고른 작업까지만 만든다.

```toml
[model]
name = "plate"
until = "bolt"        # 이 작업까지만 만든다. 뒤의 작업은 파일에 남는다

[[feature]]
id = "round"
type = "fillet"
off = true            # 이 작업을 빼고 만든다
between = [["body.end", "body.side.right"]]
radius = "2 mm"
```

| 하는 일 | 명령 |
|---|---|
| 끄고 켜기 | `feature switch <파일> <revision> <작업> true` (켜기는 `false`) |
| 차례 바꾸기 | `feature move <파일> <revision> <작업> <앞에 올 작업>` (맨 앞은 `""`) |
| 고른 작업까지 돌아가기 | `model rewind <파일> <revision> <작업>` (끝까지 다시 만들기는 `""`) |
| 되돌리기, 다시 하기 | `case undo <파일> <revision>`, `case redo <파일> <revision>` |

- `revision`은 `model read`의 답에 있다. 그 뒤에 파일이 바뀌었으면 오류를 낸다.
- `until`이 있을 때 더한 작업은 그 작업 바로 뒤에 들어간다. `until`은 새 작업으로 옮겨 간다.
- `model read`가 작업마다 상태 (`on`, `off`, `later`)와, 이 작업에 기대는 작업 (`used_by`)을 알려 준다.
- 기대는 작업까지 함께 지우거나 끄려면 `with_users`를 준다. 주지 않으면 그 작업만 바뀌고, 기대는 작업은 오류가 된다.

### 비스듬한 면

x, y, z에 나란하지 않은 평평한 면에도 스케치와 구멍을 놓는다. 면의 좌표는 원점에서 면에 내린 수선의 발에서 잰다.

- 가로 = (0, 0, 1) × n을 길이 1로 만든 것. n은 면의 바깥 법선이다. 수평인 방향이 된다.
- 세로 = n × 가로. 위를 향한다.
- 면의 가운데가 어디인지는 `shape inspect`의 `sketch_center_mm`이 알려 준다. 화면에서는 "이 면에 스케치"를 누르면 된다.

### 기울인 평면

`plane` 작업은 평면을 띄우고 돌려서 새 기준 평면을 만든다. 예제: `examples/cad/tutorials/build123d_intro/ex22_tilted_holes.toml`.

```toml
[[feature]]
id = "tilted"
type = "plane"
plane = "xy"                 # 또는 face = "body.end"
offset = "10 mm"             # 먼저 띄운다
axis = "y"                   # 그다음 이 축 둘레로 돌린다
through = [0, 0, "10 mm"]    # 축이 지나는 점
angle = 30

[[feature]]
id = "bore"
type = "extrude"
operation = "cut"
face = "tilted"              # 기준 평면의 이름
direction = "both"
distance = "through"
circle = { center = ["10 mm", 0], diameter = "4 mm" }
```

- 좌표는 처음 평면의 좌표를 종이처럼 함께 돌린 것이다. 앞 절의 "비스듬한 면"과 다르다.
- 화면에서는 이 평면에 마우스로 그린다 (`screen.md`).
- 이 평면에서 `revolve`의 축은 스케치의 가로 `"across"`나 세로 `"up"`으로 적는다.

세 점을 지나는 평면은 `plane` 대신 `points`를 적는다. 예제: `examples/cad/tutorials/freecad/attachment.toml`.

```toml
[[feature]]
id = "corners"
type = "plane"
points = [["10 mm", 0, "20 mm"], [0, "15 mm", "20 mm"], [0, 0, "8 mm"]]   # 부품의 좌표
```

- 좌표의 원점은 첫 점이다. 가로는 둘째 점 쪽이고, 세로는 셋째 점이 있는 쪽이다.
- 평면의 바깥쪽 (+)은 세 점이 시계 반대 방향으로 보이는 쪽이다. `split`의 `keep = "inward"` (기본값)는 그 반대쪽을 남긴다.
- 세 점이 한 직선에 있으면 `bad_value` 오류다.
- `offset`, `axis`, `angle`도 함께 쓸 수 있다.

### 길을 따라 밀기

```toml
[[feature]]
id = "pipe"
type = "sweep"
profile = "ring"             # 윤곽. 길의 한 끝에 길과 직각으로 그린다
path = "road"                # 길. 이어진 선 하나를 그린 스케치

[[feature]]
id = "spring"
type = "sweep"
profile = "wire"
helix = { radius = "10 mm", pitch = "5 mm", height = "15 mm" }   # axis, center, start, from (도), left도 쓴다
```

- 길이 닫혀 있으면 안 된다. 고리는 `revolve`로 만든다.
- 길의 꺾인 모서리는 이등분면에서 잇는다.

### 스케치

스케치는 두 자리에 쓴다. 따로 있는 작업 (`type = "sketch"`)으로 그려 두거나, 돌출과 회전 안에 적는다. 화면은 따로 있는 작업으로 만든다.

```toml
[[feature]]
id = "outline"
type = "sketch"
plane = "xy"                             # 또는 face = "body.end"
sketch = { points = { }, edges = [] }    # 아래와 같은 표

[[feature]]
id = "body"
type = "extrude"
profile = "outline"                      # 그려 둔 스케치. 평면은 스케치에 있으므로 적지 않는다
distance = "20 mm"
```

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
- 변에 `via = ["p1", "p2"]`를 적으면 그 점들을 차례로 지나는 매끈한 곡선이다. `lines`에서는 `spline = [[가로, 세로], ...]`이고, 베지에 곡선은 `bezier` (조절점)와 `weights` (무게)다.
- `lines`에는 식으로 정한 곡선도 적는다: `{ id = "top", formula = ["20 mm * t", "10 mm * (1 - t * t)"], range = [1, -1] }`. 두 식은 가로와 세로이고, 변수는 `t`다. `sin`과 `cos`은 도로 읽는다. 끝점 (`to`)은 적지 않는다. 앞 선은 곡선이 시작하는 자리에서 끝나야 한다. 곡선 하나로 닫힌 윤곽을 만들어도 된다.
- 식의 곡선이 꺾이면 그 자리의 `t`를 `corners = [90, 180]`에 적는다. `corners = 60`은 60마다 꺾인다는 뜻이다. 변의 이름은 `top1`, `top2`가 된다. 적지 않으면 `bad_curve` 오류를 낸다. 곡선은 식에서 크기의 1e-5배 안으로 벗어난다. 예: `cadquery/cycloidal_gear.toml`.
- 서로 떨어진 닫힌 윤곽을 여럿 그릴 수 있다. `extrude`와 `revolve`는 모두 함께 민다. 윤곽 안의 윤곽은 구멍이고, 그 구멍 안의 윤곽은 다시 살이다. 겹치거나 닿은 윤곽은 `bad_profile` 오류다. `loft`, `sweep`, `twist`에는 윤곽이 하나만 있어야 한다. 예: `build123d_intro/ex31_nested_patterns.toml`.
- 거리와 각은 그린 쪽을 따른다. 점이 선의 왼쪽에 있으면 왼쪽에 남는다.

### 막혔을 때 돌아가는 길

다른 CAD의 튜토리얼을 만들며 찾은 방법이다 (보고서 158, 197).

- **둥근 끝에 접하는 옆면의 모서리를 둥글릴 수 없다** (`invalid_shape`). 옆면을 조금 넓게 만들고, 둥글리고, 넓힌 만큼 잘라 낸다. 예: `angle_bracket.toml`, `bearing_jig.toml`.
- **`loft`로 만든 입체에 `shell`을 쓰면 면이 접힌다** (`invalid_shape`). 안쪽 윤곽을 스케치 두 개로 그리고 `operation = "cut"`인 `loft`로 파낸다. 예: `paste_sleeve.toml`.
- **`shell`이 실패한다.** `corners = "round"`로 바꾼다. 예: `build123d_steps/key_cap.toml`.
- **안팎이 함께 굽은 판의 모서리는** 안쪽을 먼저 둥글리고 바깥쪽을 나중에 둥글린다. 예: `sm_hanger.toml`.

## 4. 면 이름

- 홈이 면을 둘로 나누면 두 조각이 같은 이름을 쓴다. 조건은 두 조각에 모두 걸린다.
- 이름의 면이 없으면 오류를 낸다. 비슷한 면을 짐작해서 고르지 않는다.
- `at`이나 `between`의 순서를 바꾸면 이름의 번호도 바뀐다. 새 구멍은 목록의 끝에 더한다.
- STEP을 쓴 뒤 Nuri가 다시 읽어, 면마다 이름, 넓이, 중심이 엔진의 값과 같은지 확인한다. 다르면 파일을 남기지 않고 오류를 낸다.

## 5. 조립품

부품 여러 개를 면끼리 맞춰 놓고, 부품마다 입체가 하나씩 있는 STEP을 만든다. 접촉 해석 (`solid3d_contact`)이 이 STEP을 읽는다. 예제: `examples/cad/bolted_plates.toml` (판 두 장, 볼트 두 개, 너트 두 개).

```
julia --project=. bin/nuri.jl assembly describe
julia --project=. bin/nuri.jl assembly build examples/cad/bolted_plates.toml
julia --project=. bin/nuri.jl assembly read examples/cad/bolted_plates.toml
```

```toml
[assembly]
name = "covered_box"

[[part]]
id = "box"
file = "box.toml"          # CAD 모델이나 STEP. 프로젝트 폴더에서 본 경로
fixed = true               # 고정한 부품이 없으면 첫 부품을 고정한다

[[part]]
id = "cover"
file = "cover.step"
at = [0, 0, "80 mm"]       # 맞추기 전의 자리. turn = [x, y, z] (도)도 쓴다

[[mate]]
id = "seat"
type = "contact"
faces = ["box/body.end", "cover/part.1"]   # "부품/면 이름". STEP의 면은 part.<면 번호>
```

| `type` | 면 | 되는 일 |
|---|---|---|
| `contact` | 평면 둘 | 마주 보고 닿는다. `distance`를 적으면 그만큼 띄운다 |
| `flush` | 평면 둘 | 같은 쪽을 보고 한 평면에 놓인다. `distance`만큼 옮긴다 |
| `coaxial` | 둥근 면 둘 | 중심선이 겹친다 |
| `angle` | 평면 둘 | 바깥 방향 사이의 각이 `angle` (도)이다. 0은 같은 쪽, 180은 마주 봄 |

- 맞춤이 모자라도 만든다. 지금 자리에서 조금만 움직인 답을 쓴다. `freedom`은 부품이 아직 움직일 수 있는 방향의 수다 (6은 자유, 0은 다 정해짐).
- 맞춤끼리 어긋나면 `mate_conflict` 오류를 낸다. 어느 맞춤과 어긋나는지 적는다. `mate set`은 이때 파일을 바꾸지 않는다.
- 맞춤 하나를 잠시 끄려면 `off = true`를 적는다.
- `[parameters]`의 치수를 `at`, `turn`, `distance`, `angle`의 식에 쓴다.
- 모델인 부품을 고치면 `assembly build`가 그 부품의 STEP도 다시 만든다.
- `assembly build`는 서로 파고든 부품과 겹친 부피를 `overlaps`에 적는다. 억지 끼움이면 겹치는 것이 맞다.
- 결과에서 입체의 이름은 부품의 `id`, 면의 이름은 `부품/면 이름`이다. 접촉 해석의 `parts`와 `faces`에 그대로 쓴다.
- 조작 `contact_find`가 만든 STEP에서 맞닿거나 겹친 부품과 그 면을 찾는다. 화면에서는 "접촉 해석 만들기"를 누른다 (`docs/screen.md`의 "접촉 해석").
- 부품 파일에는 입체가 하나만 있어야 한다. 조립품 파일은 예외다.

### 조립품 안의 조립품

`file`에 다른 조립품 (`.toml`)을 적는다. 예: `examples/cad/tutorials/hinged_box/assembly_nested.toml`.

- 안의 조립품은 자기 맞춤을 푼 모습 그대로 한 덩어리로 움직인다. 바깥의 맞춤이 그 안의 부품을 따로 움직이지 않는다.
- 면의 이름은 `부품/안의 부품/면 이름`이다: `base/box_leaf/hem.side.inside`. 결과에서 입체의 이름은 `base/box_leaf`다.
- 같은 조립품을 여러 번 쓸 수 있다. 쓰는 곳마다 안의 치수를 다르게 할 수는 없다.
- 조립품이 자기를 담으면 `assembly_loop` 오류를 낸다.

## 6. 아직 안 되는 것

- 부품을 움직여 보기, 가져온 STEP의 치수 바꾸기.
- 굽은 면 위의 스케치와 구멍.
- 식으로 정한 곡선을 마우스로 그리는 스케치 (`sketch`)에 넣기. `lines`에만 적을 수 있다.
- 판금 전용 기능, 재질의 밀도로 질량 보이기.
