# 모델 파일에 쓸 수 있는 작업 (feature)과 그 키를 한곳에 적는다. 검사와 안내가 같은 표를 쓴다.

"""
    FeatureKey(name, kind, required, default, description; choices=String[])

작업의 키 하나. `default`는 안내에 보여 줄 기본값의 글이다. `kind`는 값의 꼴이고, 화면이 알맞은 칸을 고르는 데 쓴다.

- `"length"`, `"number"`: 식 하나. `"depth"`: 길이나 `choices`의 낱말. `"choice"`: `choices` 가운데 하나.
- `"point"`: [가로, 세로]. `"points"`: 점의 목록. `"move"`: [x, y, z]. `"space_points"`: [x, y, z] 셋의 목록.
- `"face"`, `"faces"`, `"face_pairs"`: 면 이름, 그 목록, 두 이름의 목록. `"features"`: 작업 id의 목록.
- `"rectangle"`, `"circle"`, `"ellipse"`, `"lines"`, `"sketch"`: 윤곽의 표.
- `"flag"`: true나 false. `"text"`: 글자. `"helix"`: 감아 올라가는 길의 표.
- `"file"`: STEP 파일의 경로. `"sketch_id"`: 앞에 있는 `sketch` 작업의 id. `"sketch_ids"`: 그 id 둘 이상의 목록.
"""
struct FeatureKey
    name::String
    kind::String
    required::Bool
    default::String
    description::String
    choices::Vector{String}
end

FeatureKey(name, kind, required, default, description; choices=String[]) = FeatureKey(name, kind, required, default, description, choices)

"""
    FeatureType(name, description, keys, face_names)

작업 한 종류. `face_names`는 그 작업이 만드는 면의 이름이다 (`<id>`는 작업의 `id`).
"""
struct FeatureType
    name::String
    description::String
    keys::Vector{FeatureKey}
    face_names::Vector{String}
end

const PROFILE_KEY = FeatureKey("profile", "sketch_id", false, "", "윤곽으로 쓸 앞의 `sketch` 작업의 id. 이때는 평면과 다른 윤곽을 적지 않는다")

const EXTRUDE_KEYS = [
    PROFILE_KEY,
    FeatureKey("outline", "face", false, "", "평평한 면의 이름. 그 면의 테두리를 그대로 윤곽으로 써서, 면의 바깥으로 밀거나 안으로 파낸다. 이때는 평면과 다른 윤곽을 적지 않는다"),
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다. \"common\": 겹친 곳만 남긴다"; choices=["add", "cut", "common"]),
    FeatureKey("plane", "choice", false, "", "스케치 평면 \"xy\", \"xz\", \"yz\". `plane`과 `face` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 스케치까지의 거리 (길이)"),
    FeatureKey("face", "face", false, "", "스케치를 놓을 평평한 면의 이름이나 `plane` 작업의 id. 좌표는 모델의 좌표다 (법선이 z면 x, y. y면 x, z. x면 y, z). 비스듬한 면은 가로가 수평 (z × 법선), 세로가 비탈을 올라가는 방향 (법선 × 가로)이고, 점 P의 좌표는 P와 두 방향의 내적이다. shape_inspect의 sketch_center_mm이 면의 가운데를 이 좌표로 알려 준다"),
    FeatureKey("lines", "lines", false, "", "닫힌 윤곽. 선마다 {id, to = [가로, 세로]}. 첫 선은 마지막 선의 끝에서 시작한다. 원호는 지나는 점 `through`를, 타원의 호는 타원의 중심 `ellipse`를 더한다. 매끈한 곡선은 차례로 지날 점의 목록 `spline`을, 베지에 곡선은 두 끝 사이 조절점의 목록 `bezier` (무게는 모든 점의 `weights`)를 더한다. 식으로 정한 곡선은 `to` 없이 {id, formula = [\"가로의 식\", \"세로의 식\"], range = [처음 t, 마지막 t]}이고, 식에 변수 t를 쓴다 (각도는 도). 꺾이는 자리가 있으면 `corners`에 그 t의 목록이나 간격을 적는다. 그러면 변의 id는 <id>1, <id>2, ...다. 타원의 축은 가로와 세로이고, 호는 두 끝점 사이의 짧은 쪽이다"),
    FeatureKey("rectangle", "rectangle", false, "", "{corner = [가로, 세로], size = [가로, 세로]}. 변의 id는 bottom, right, top, left"),
    FeatureKey("circle", "circle", false, "", "{center = [가로, 세로], diameter = 길이}. 옆면의 id는 round"),
    FeatureKey("ellipse", "ellipse", false, "", "{center = [가로, 세로], size = [가로 전체, 세로 전체]}. 옆면의 id는 round"),
    FeatureKey("sketch", "sketch", false, "", "점, 변, 원과 조건으로 그린 윤곽. {points = {이름 = [가로, 세로]}, edges = [{id, from, to, center}], circles = [{id, center, radius}], rules = [{rule, of, value}]}. 자리는 그린 대로 대충 적고, 정확한 크기는 rules에 적는다. `center`가 있는 변은 from에서 to까지 시계 반대 방향의 원호다. `via = [점, ...]`가 있는 변은 그 점들을 차례로 지나는 매끈한 곡선이다. 안쪽의 닫힌 윤곽은 구멍이 된다. 서로 떨어진 윤곽이 여럿이면 함께 밀거나 돌린다 (`loft`, `sweep`, `twist`에는 하나만 쓴다). `helper = true`인 변은 조건에만 쓴다"),
    FeatureKey("distance", "depth", false, "", "돌출 길이. \"next\"는 다음 면을 만날 때까지다 (파낼 때는 처음 만나는 살만 뚫는다). 파낼 때는 \"through\" (끝까지)도 된다. `distance`와 `until` 가운데 하나를 꼭 쓴다"; choices=["through", "next"]),
    FeatureKey("until", "face", false, "", "이 면까지 민다. 면의 이름이나 `plane` 작업의 id. 평평한 면은 끝없이 넓혀서 본다. 굽은 면은 윤곽 전체와 만나야 한다"),
    FeatureKey("widen", "length", false, "", "윤곽을 바깥으로 띄우는 거리. 음수이면 안으로 줄인다. 윤곽 안의 구멍은 반대로 바뀐다. 둥근 모퉁이가 생기면 옆면의 id는 corner다"),
    FeatureKey("band", "length", false, "", "윤곽의 바깥 테두리를 따라 도는 이 폭의 띠만 밀거나 파낸다. 양수이면 테두리의 안쪽, 음수이면 바깥쪽이다. 윤곽 안의 구멍은 보지 않는다. `widen`이 있으면 먼저 띄운다. 새 테두리의 옆면은 band.<원래 id>다"),
    FeatureKey("widen_corners", "choice", false, "\"round\"", "`widen`이나 `band`로 윤곽을 띄울 때 벌어지는 모퉁이를 \"round\" (둥글게)나 \"sharp\" (뾰족하게) 잇는다"; choices=["round", "sharp"]),
    FeatureKey("direction", "choice", false, "\"auto\"", "`plane`: \"positive\", \"negative\", \"both\" (양쪽 절반씩). `face`: \"outward\", \"inward\", \"both\". 자동: 평면은 positive, 면에 더하면 outward, 면을 파내면 inward"; choices=["positive", "negative", "outward", "inward", "both"]),
    FeatureKey("twist", "number", false, "0", "밀면서 돌리는 각 전체 (도, 미는 방향에 대한 오른손 방향). `distance`가 길이일 때만 쓴다"),
    FeatureKey("twist_at", "point", false, "[0, 0]", "돌리는 축이 지나는 스케치의 점"),
]

# 돌출과 회전이 같이 쓰는 윤곽의 키
const PROFILE_KEYS = filter(key -> key.name in ("lines", "rectangle", "circle", "ellipse", "sketch"), EXTRUDE_KEYS)

const REVOLVE_KEYS = [
    PROFILE_KEY,
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다. \"common\": 겹친 곳만 남긴다"; choices=["add", "cut", "common"]),
    FeatureKey("plane", "choice", false, "", "스케치 평면 \"xy\", \"xz\", \"yz\". `profile`이 없으면 꼭 적는다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 스케치까지의 거리 (길이)"),
    PROFILE_KEYS...,
    FeatureKey("axis", "choice", true, "", "회전축의 방향 \"x\", \"y\", \"z\". 스케치 평면 안의 축이어야 한다. 기울인 평면에서는 스케치의 가로 \"across\"나 세로 \"up\"을 쓴다"; choices=["x", "y", "z", "across", "up"]),
    FeatureKey("axis_at", "length", false, "0", "스케치 평면의 다른 축에서 회전축이 있는 자리 (길이). 윤곽은 회전축을 넘지 않는다"),
    FeatureKey("angle", "number", false, "360", "돌리는 각 (도, 단위 없는 숫자)"),
    FeatureKey("direction", "choice", false, "\"positive\"", "\"positive\": 축의 + 방향에 대한 오른손 방향. \"negative\": 반대. \"both\": 양쪽 절반씩"; choices=["positive", "negative", "both"]),
]

const LOFT_KEYS = [
    FeatureKey("profiles", "sketch_ids", true, "", "이을 `sketch` 작업의 id [id, id, ...]. 둘 이상을 이을 차례로 적는다. 구멍이 없는 윤곽이어야 한다"),
    FeatureKey("smooth", "flag", false, "false", "true이면 매끈한 곡면으로 잇는다. 아니면 이웃한 둘을 곧게 잇는다"),
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다. \"common\": 겹친 곳만 남긴다"; choices=["add", "cut", "common"]),
]

const SWEEP_KEYS = [
    FeatureKey("profile", "sketch_id", true, "", "밀 윤곽을 그린 `sketch` 작업의 id. 길의 한 끝에 길과 직각으로 놓는다"),
    FeatureKey("path", "sketch_id", false, "", "길을 그린 `sketch` 작업의 id. 이어진 선 하나이고 닫히지 않는다. `path`와 `helix` 가운데 하나를 쓴다"),
    FeatureKey("helix", "helix", false, "", "감아 올라가는 길 {radius, pitch = 한 바퀴에 오르는 길이, height, axis = \"z\", center = [0, 0], start = 0, from = 0, left = false}. from은 시작 각 (도): z축이면 x축, x축이면 y축, y축이면 z축에서 잰다. left = true이면 왼쪽으로 감는다"),
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다. \"common\": 겹친 곳만 남긴다"; choices=["add", "cut", "common"]),
]

const PLANE_KEYS = [
    FeatureKey("plane", "choice", false, "", "처음 평면 \"xy\", \"xz\", \"yz\". `plane`, `face`, `points` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("face", "face", false, "", "처음 평면으로 쓸 평평한 면의 이름이나 다른 `plane` 작업의 id"),
    FeatureKey("points", "space_points", false, "", "처음 평면이 지나는 세 점 [[x, y, z], ...]. 좌표의 원점은 첫 점, 가로는 둘째 점 쪽, 세로는 셋째 점이 있는 쪽이다. + 쪽은 세 점이 시계 반대 방향으로 보이는 쪽이다"),
    FeatureKey("offset", "length", false, "0", "먼저 띄우는 거리. 면이면 부품의 바깥쪽이 +다"),
    FeatureKey("axis", "choice", false, "", "그다음에 돌리는 축의 방향"; choices=["x", "y", "z"]),
    FeatureKey("through", "move", false, "[0, 0, 0]", "돌리는 축이 지나는 점 [x, y, z]"),
    FeatureKey("angle", "number", false, "", "돌리는 각 (도, 오른손 방향). `axis`와 함께 쓴다"),
]

const DRAFT_KEYS = [
    FeatureKey("faces", "faces", true, "", "기울일 면의 이름 [면, ...]"),
    FeatureKey("from", "face", true, "", "크기가 바뀌지 않는 중립면의 이름이나 `plane` 작업의 id. 여기서 멀어질수록 가늘어진다"),
    FeatureKey("angle", "number", true, "", "기울이는 각 (도). 음수이면 멀어질수록 굵어진다"),
]

const TEXT_KEYS = [
    FeatureKey("text", "text", true, "", "쓸 글자"),
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 도드라지게 한다. \"cut\": 새긴다"; choices=["add", "cut"]),
    FeatureKey("plane", "choice", false, "", "글자를 놓을 평면. `plane`과 `face` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 글자까지의 거리"),
    FeatureKey("face", "face", false, "", "글자를 놓을 평평한 면의 이름이나 `plane` 작업의 id. 바깥에서 바로 읽힌다"),
    FeatureKey("at", "point", true, "", "글자 전체의 가운데 [가로, 세로]"),
    FeatureKey("size", "length", true, "", "글꼴의 크기. 대문자의 높이는 이 값의 약 0.7배다"),
    FeatureKey("depth", "length", true, "", "도드라지는 높이나 새기는 깊이"),
    FeatureKey("turn", "number", false, "0", "글자를 돌리는 각 (도, 바깥에서 볼 때 시계 반대 방향)"),
    FeatureKey("font", "text", false, "\"sans-serif\"", "글꼴의 이름이나 .ttf 파일의 경로. 컴퓨터마다 있는 글꼴이 다르므로, 같은 모양이 필요하면 적는다"),
    FeatureKey("bold", "flag", false, "false", "굵은 글자"),
]

const SPLIT_KEYS = [
    FeatureKey("plane", "choice", false, "", "자르는 평면 \"xy\", \"xz\", \"yz\". `plane`과 `face` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 자르는 자리까지의 거리"),
    FeatureKey("face", "face", false, "", "자르는 평면으로 쓸 평평한 면의 이름이나 `plane` 작업의 id"),
    FeatureKey("keep", "choice", false, "\"auto\"", "남길 쪽. `plane`: \"positive\" (자동), \"negative\". `face`: \"inward\" (자동), \"outward\""; choices=["positive", "negative", "inward", "outward"]),
]

const PATTERN_KEYS = [
    FeatureKey("features", "features", true, "", "되풀이할 앞 작업의 id [id, ...]. extrude, revolve, loft, sweep, hole, text, pattern, `features`가 있는 mirror. 이 작업들이 만든 모서리의 fillet과 chamfer도 함께 적을 수 있다"),
    FeatureKey("count", "number", true, "", "원래 것을 포함한 개수 (2 이상)"),
    FeatureKey("move", "move", false, "", "곧은 반복: 이웃한 둘 사이의 이동 [x, y, z]. `move`와 `axis` 가운데 하나를 쓴다"),
    FeatureKey("axis", "choice", false, "", "둥근 반복: 회전축의 방향 \"x\", \"y\", \"z\""; choices=["x", "y", "z"]),
    FeatureKey("center", "point", false, "[0, 0]", "둥근 반복: 회전축이 지나는 점. z축이면 x, y. y축이면 x, z. x축이면 y, z"),
    FeatureKey("angle", "number", false, "360 / count", "둥근 반복: 이웃한 둘 사이의 각 (도, 오른손 방향)"),
]

const MIRROR_KEYS = [
    FeatureKey("plane", "choice", false, "", "거울 평면 \"xy\", \"xz\", \"yz\". `plane`과 `face` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("face", "face", false, "", "거울로 쓸 평평한 면의 이름이나 `plane` 작업의 id"),
    FeatureKey("offset", "length", false, "0", "원점에서 거울 평면까지의 거리 (길이)"),
    FeatureKey("features", "features", false, "", "비출 앞 작업의 id [id, ...] (`pattern`과 같은 작업). 없으면 지금까지 만든 형상 전체를 비춰 더한다"),
]

const SHELL_KEYS = [
    FeatureKey("open", "faces", false, "", "없애서 열어 둘 면의 이름 [면, ...]. 없으면 속이 빈 닫힌 입체가 된다"),
    FeatureKey("thickness", "length", true, "", "벽 두께"),
    FeatureKey("side", "choice", false, "\"inside\"", "\"inside\": 바깥 면은 그대로 두고 안쪽을 파낸다. \"outside\": 지금 형상을 빈 속으로 삼고 바깥에 벽을 두른다"; choices=["inside", "outside"]),
    FeatureKey("corners", "choice", false, "\"sharp\"", "옮긴 면이 벌어지는 모서리를 \"sharp\" (뾰족하게)나 \"round\" (둥글게) 잇는다"; choices=["sharp", "round"]),
]

const HOLE_KEYS = [
    FeatureKey("face", "face", true, "", "구멍을 뚫을 평평한 면의 이름"),
    FeatureKey("at", "points", false, "", "구멍 중심의 목록 [[가로, 세로], ...]. 좌표는 모델의 좌표다 (`extrude`의 `face`와 같다). `at`과 `inset` 가운데 하나를 쓴다"),
    FeatureKey("inset", "length", false, "", "면의 테두리를 이 거리만큼 안으로 띄우고, 그 모퉁이마다 구멍을 뚫는다. 순서는 왼쪽 아래 모퉁이부터 시계 반대 방향이다. 매끄럽게 이어지는 자리는 모퉁이가 아니다"),
    FeatureKey("diameter", "length", true, "", "지름"),
    FeatureKey("depth", "depth", false, "\"through\"", "깊이. \"through\"는 그 방향의 살을 끝까지 뚫는다"; choices=["through"]),
    FeatureKey("counterbore", "length", false, "", "볼트 머리가 들어갈 자리의 지름. `counterbore_depth`와 함께 쓴다"),
    FeatureKey("counterbore_depth", "length", false, "", "볼트 머리가 들어갈 자리의 깊이"),
    FeatureKey("countersink", "length", false, "", "접시머리 자리의 지름 (면에서 잰다)"),
    FeatureKey("countersink_angle", "number", false, "90", "접시머리 자리의 벌어진 각 (도)"),
]

const EDGE_KEYS = [
    FeatureKey("between", "face_pairs", false, "", "모서리를 이루는 두 면의 이름 [[면, 면], ...]"),
    FeatureKey("around", "faces", false, "", "둘레의 모서리를 모두 고를 면의 이름 [면, ...]"),
]

const IMPORT_KEYS = [
    FeatureKey("step", "file", true, "", "가져올 STEP 파일. 해석 케이스처럼 프로젝트 폴더에서 본 경로를 적는다"),
]

const REMOVE_KEYS = [
    FeatureKey("faces", "faces", true, "", "지울 면의 이름 [면, ...]. 구멍은 벽과 바닥을, 둥글기는 둥근 면을 모두 적는다"),
]

const INNER_SPACE_KEYS = [
    FeatureKey("openings", "faces", false, "", "통로가 끝나는 평평한 면의 이름 [면, ...]. 면 안의 구멍을 막는다. 없으면 끝이 둘 이상인 통로 가운데 가장 큰 것을 스스로 찾는다"),
]

const SKETCH_KEYS = [filter(key -> key.name in ("plane", "offset", "face"), EXTRUDE_KEYS); PROFILE_KEYS]

const FEATURE_TYPES = [
    FeatureType("sketch", "평면이나 면에 윤곽을 그린다. 형상은 바뀌지 않는다. 뒤의 작업이 이것을 `profile`, `profiles`, `path`로 쓴다. 길은 `sketch`로 그린다", SKETCH_KEYS, ["없다"]),
    FeatureType("plane", "기울인 기준 평면을 만든다. 형상은 바뀌지 않는다. 뒤의 작업이 `face`에 이 id를 적는다. 좌표는 처음 평면의 좌표를 종이처럼 함께 돌린 것이다", PLANE_KEYS, ["없다"]),
    FeatureType("import", "STEP 파일의 형상을 가져온다. 첫 작업으로만 쓴다", IMPORT_KEYS, ["<id>.<면 번호> (번호는 명령 faces와 화면에 나오는 것)"]),
    FeatureType("extrude", "윤곽을 그려 곧게 밀어 낸다. 살을 더하거나 파낸다", EXTRUDE_KEYS,
                ["<id>.side.<선 id>", "<id>.start", "<id>.end"]),
    FeatureType("revolve", "윤곽을 그려 축 둘레로 돌린다. 살을 더하거나 파낸다", REVOLVE_KEYS,
                ["<id>.side.<선 id>", "<id>.start (360도가 아닐 때)", "<id>.end (360도가 아닐 때)"]),
    FeatureType("loft", "스케치 둘 이상의 윤곽을 차례로 이어 입체를 만든다. 살을 더하거나 파낸다", LOFT_KEYS,
                ["<id>.side.<첫 스케치의 선 id>", "<id>.start", "<id>.end"]),
    FeatureType("sweep", "윤곽을 길을 따라 민다. 굽은 관, 스프링, 나사산을 만든다", SWEEP_KEYS,
                ["<id>.side.<선 id>", "<id>.start", "<id>.end"]),
    FeatureType("hole", "면에 둥근 구멍을 뚫는다. 볼트 머리와 접시머리 자리도 판다", HOLE_KEYS,
                ["<id>.<순서>.wall", "<id>.<순서>.floor", "<id>.<순서>.seat와 seat_floor (볼트 머리)", "<id>.<순서>.sink (접시머리)"]),
    FeatureType("fillet", "모서리를 둥글게 한다",
                [EDGE_KEYS; FeatureKey("radius", "length", true, "", "반지름")], ["<id>.<순서>.face", "<id>.corner"]),
    FeatureType("chamfer", "모서리를 비스듬히 깎는다",
                [EDGE_KEYS; FeatureKey("distance", "length", true, "", "모서리에서 깎는 거리")], ["<id>.<순서>.face", "<id>.corner"]),
    FeatureType("draft", "면을 기울인다 (틀에서 빼내는 기울기)", DRAFT_KEYS, ["없다 (원래 이름을 쓴다)"]),
    FeatureType("shell", "속을 파내거나 바깥에 둘러 두께가 같은 벽만 남긴다", SHELL_KEYS, ["<id>.inner.<바깥 면의 이름> (outside이면 <id>.outer.<이름>)", "<id>.rim", "<id>.corner (둥근 모서리)"]),
    FeatureType("text", "글자를 도드라지게 하거나 새긴다", TEXT_KEYS, ["<id>.side", "<id>.start", "<id>.end"]),
    FeatureType("split", "평면으로 잘라 한쪽만 남긴다", SPLIT_KEYS, ["<id>.face (자른 면)"]),
    FeatureType("remove", "면을 지우고 둘레의 면을 늘려 메운다. 구멍, 홈, 둥글기를 없앤다", REMOVE_KEYS, ["없다"]),
    FeatureType("inner_space", "관의 열린 끝을 막고, 살 대신 유체가 채우는 속 공간을 형상으로 삼는다", INNER_SPACE_KEYS, ["<id>.open.<순서> (막은 끝)", "벽은 원래 이름"]),
    FeatureType("pattern", "앞 작업을 같은 간격으로 되풀이한다", PATTERN_KEYS, ["<id>.<순서>.<원래 이름> (순서는 2부터)"]),
    FeatureType("mirror", "앞 작업이나 형상 전체를 거울에 비춰 더한다", MIRROR_KEYS, ["<id>.<원래 이름>"]),
]

"""
    feature_types() -> Vector{FeatureType}

모델 파일에 쓸 수 있는 작업의 목록.
"""
feature_types() = FEATURE_TYPES

function find_feature_type(name, where::AbstractString)
    for feature_type in FEATURE_TYPES
        if feature_type.name == name
            return feature_type
        end
    end
    throw(ModelError("unknown_feature_type", "unknown feature type $(repr(name))"; where=where,
                     hint="Available: $(join([entry.name for entry in FEATURE_TYPES], ", "))"))
end

"""
    feature_description([name]) -> String

작업의 키, 기본값, 만드는 면의 이름을 글로 돌려준다. `name`이 없으면 작업의 목록이다.
"""
feature_description() = join(["$(rpad(entry.name, 9)) $(entry.description)" for entry in FEATURE_TYPES], "\n")

function feature_description(name::AbstractString)
    feature_type = find_feature_type(name, "")
    lines = ["$(feature_type.name): $(feature_type.description)"]
    for key in feature_type.keys
        need = key.required ? "필수" : (isempty(key.default) ? "선택" : "기본 $(key.default)")
        push!(lines, "  $(rpad(key.name, 10)) ($(need)) $(key.description)")
    end
    push!(lines, "  만드는 면: $(join(feature_type.face_names, ", "))")
    return join(lines, "\n")
end
