# 모델 파일에 쓸 수 있는 작업 (feature)과 그 키를 한곳에 적는다. 검사와 안내가 같은 표를 쓴다.

"""
    FeatureKey(name, kind, required, default, description; choices=String[])

작업의 키 하나. `default`는 안내에 보여 줄 기본값의 글이다. `kind`는 값의 꼴이고, 화면이 알맞은 칸을 고르는 데 쓴다.

- `"length"`, `"number"`: 식 하나. `"depth"`: 길이나 `"through"`. `"choice"`: `choices` 가운데 하나.
- `"point"`: [가로, 세로]. `"points"`: 점의 목록. `"move"`: [x, y, z].
- `"face"`, `"faces"`, `"face_pairs"`: 면 이름, 그 목록, 두 이름의 목록. `"features"`: 작업 id의 목록.
- `"rectangle"`, `"circle"`, `"ellipse"`, `"lines"`, `"sketch"`: 윤곽의 표.
- `"file"`: STEP 파일의 경로. `"sketch_id"`: 앞에 있는 `sketch` 작업의 id. `"sketch_ids"`: 그 id 두 개의 목록.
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
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다"; choices=["add", "cut"]),
    FeatureKey("plane", "choice", false, "", "스케치 평면 \"xy\", \"xz\", \"yz\". `plane`과 `face` 가운데 하나를 쓴다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 스케치까지의 거리 (길이)"),
    FeatureKey("face", "face", false, "", "스케치를 놓을 평평한 면의 이름. 좌표는 모델의 좌표다 (법선이 z면 x, y. y면 x, z. x면 y, z). 비스듬한 면은 가로가 수평 (z × 법선), 세로가 비탈을 올라가는 방향 (법선 × 가로)이고, 점 P의 좌표는 P와 두 방향의 내적이다. shape_inspect의 sketch_center_mm이 면의 가운데를 이 좌표로 알려 준다"),
    FeatureKey("lines", "lines", false, "", "닫힌 윤곽. 선마다 {id, to = [가로, 세로]}. 첫 선은 마지막 선의 끝에서 시작한다. 원호는 지나는 점 `through`를, 타원의 호는 타원의 중심 `ellipse`를 더한다. 타원의 축은 가로와 세로이고, 호는 두 끝점 사이의 짧은 쪽이다"),
    FeatureKey("rectangle", "rectangle", false, "", "{corner = [가로, 세로], size = [가로, 세로]}. 변의 id는 bottom, right, top, left"),
    FeatureKey("circle", "circle", false, "", "{center = [가로, 세로], diameter = 길이}. 옆면의 id는 round"),
    FeatureKey("ellipse", "ellipse", false, "", "{center = [가로, 세로], size = [가로 전체, 세로 전체]}. 옆면의 id는 round"),
    FeatureKey("sketch", "sketch", false, "", "점, 변, 원과 조건으로 그린 윤곽. {points = {이름 = [가로, 세로]}, edges = [{id, from, to, center}], circles = [{id, center, radius}], rules = [{rule, of, value}]}. 자리는 그린 대로 대충 적고, 정확한 크기는 rules에 적는다. `center`가 있는 변은 from에서 to까지 시계 반대 방향의 원호다. 안쪽의 닫힌 윤곽은 구멍이 된다. `helper = true`인 변은 조건에만 쓴다"),
    FeatureKey("distance", "depth", true, "", "돌출 길이. 파낼 때는 \"through\" (끝까지)도 된다"),
    FeatureKey("direction", "choice", false, "\"auto\"", "`plane`: \"positive\", \"negative\", \"both\" (양쪽 절반씩). `face`: \"outward\", \"inward\", \"both\". 자동: 평면은 positive, 면에 더하면 outward, 면을 파내면 inward"; choices=["positive", "negative", "outward", "inward", "both"]),
]

# 돌출과 회전이 같이 쓰는 윤곽의 키
const PROFILE_KEYS = filter(key -> key.name in ("lines", "rectangle", "circle", "ellipse", "sketch"), EXTRUDE_KEYS)

const REVOLVE_KEYS = [
    PROFILE_KEY,
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다"; choices=["add", "cut"]),
    FeatureKey("plane", "choice", false, "", "스케치 평면 \"xy\", \"xz\", \"yz\". `profile`이 없으면 꼭 적는다"; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "`plane`에서 스케치까지의 거리 (길이)"),
    PROFILE_KEYS...,
    FeatureKey("axis", "choice", true, "", "회전축의 방향 \"x\", \"y\", \"z\". 스케치 평면 안의 축이어야 한다"; choices=["x", "y", "z"]),
    FeatureKey("axis_at", "length", false, "0", "스케치 평면의 다른 축에서 회전축이 있는 자리 (길이). 윤곽은 회전축을 넘지 않는다"),
    FeatureKey("angle", "number", false, "360", "돌리는 각 (도, 단위 없는 숫자)"),
    FeatureKey("direction", "choice", false, "\"positive\"", "\"positive\": 축의 + 방향에 대한 오른손 방향. \"negative\": 반대. \"both\": 양쪽 절반씩"; choices=["positive", "negative", "both"]),
]

const LOFT_KEYS = [
    FeatureKey("profiles", "sketch_ids", true, "", "이을 두 `sketch` 작업의 id [id, id]. 구멍이 없는 윤곽이고, 변의 수가 같아야 한다"),
    FeatureKey("operation", "choice", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다"; choices=["add", "cut"]),
]

const PATTERN_KEYS = [
    FeatureKey("features", "features", true, "", "되풀이할 앞 작업의 id [id, ...]. extrude, revolve, loft, hole, pattern, `features`가 있는 mirror"),
    FeatureKey("count", "number", true, "", "원래 것을 포함한 개수 (2 이상)"),
    FeatureKey("move", "move", false, "", "곧은 반복: 이웃한 둘 사이의 이동 [x, y, z]. `move`와 `axis` 가운데 하나를 쓴다"),
    FeatureKey("axis", "choice", false, "", "둥근 반복: 회전축의 방향 \"x\", \"y\", \"z\""; choices=["x", "y", "z"]),
    FeatureKey("center", "point", false, "[0, 0]", "둥근 반복: 회전축이 지나는 점. z축이면 x, y. y축이면 x, z. x축이면 y, z"),
    FeatureKey("angle", "number", false, "360 / count", "둥근 반복: 이웃한 둘 사이의 각 (도, 오른손 방향)"),
]

const MIRROR_KEYS = [
    FeatureKey("plane", "choice", true, "", "거울 평면 \"xy\", \"xz\", \"yz\""; choices=["xy", "xz", "yz"]),
    FeatureKey("offset", "length", false, "0", "원점에서 거울 평면까지의 거리 (길이)"),
    FeatureKey("features", "features", false, "", "비출 앞 작업의 id [id, ...]. 없으면 지금까지 만든 형상 전체를 비춰 더한다"),
]

const SHELL_KEYS = [
    FeatureKey("open", "faces", true, "", "없애서 열어 둘 면의 이름 [면, ...]"),
    FeatureKey("thickness", "length", true, "", "벽 두께. 바깥 면은 그대로 두고 안쪽을 파낸다"),
]

const HOLE_KEYS = [
    FeatureKey("face", "face", true, "", "구멍을 뚫을 평평한 면의 이름"),
    FeatureKey("at", "points", true, "", "구멍 중심의 목록 [[가로, 세로], ...]. 좌표는 모델의 좌표다 (`extrude`의 `face`와 같다)"),
    FeatureKey("diameter", "length", true, "", "지름"),
    FeatureKey("depth", "depth", false, "\"through\"", "깊이. \"through\"는 그 방향의 살을 끝까지 뚫는다"),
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

const SKETCH_KEYS = [filter(key -> key.name in ("plane", "offset", "face"), EXTRUDE_KEYS);
                     FeatureKey("sketch", "sketch", true, "", only(key.description for key in PROFILE_KEYS if key.name == "sketch"))]

const FEATURE_TYPES = [
    FeatureType("sketch", "평면이나 면에 윤곽을 그린다. 형상은 바뀌지 않는다. extrude나 revolve의 `profile`이 이것을 쓴다", SKETCH_KEYS, ["없다"]),
    FeatureType("import", "STEP 파일의 형상을 가져온다. 첫 작업으로만 쓴다", IMPORT_KEYS, ["<id>.<면 번호> (번호는 명령 faces와 화면에 나오는 것)"]),
    FeatureType("extrude", "윤곽을 그려 곧게 밀어 낸다. 살을 더하거나 파낸다", EXTRUDE_KEYS,
                ["<id>.side.<선 id>", "<id>.start", "<id>.end"]),
    FeatureType("revolve", "윤곽을 그려 축 둘레로 돌린다. 살을 더하거나 파낸다", REVOLVE_KEYS,
                ["<id>.side.<선 id>", "<id>.start (360도가 아닐 때)", "<id>.end (360도가 아닐 때)"]),
    FeatureType("loft", "두 스케치의 윤곽을 곧게 이어 입체를 만든다. 살을 더하거나 파낸다", LOFT_KEYS,
                ["<id>.side.<첫 스케치의 선 id>", "<id>.start", "<id>.end"]),
    FeatureType("hole", "면에 둥근 구멍을 뚫는다. 볼트 머리와 접시머리 자리도 판다", HOLE_KEYS,
                ["<id>.<순서>.wall", "<id>.<순서>.floor", "<id>.<순서>.seat와 seat_floor (볼트 머리)", "<id>.<순서>.sink (접시머리)"]),
    FeatureType("fillet", "모서리를 둥글게 한다",
                [EDGE_KEYS; FeatureKey("radius", "length", true, "", "반지름")], ["<id>.<순서>.face", "<id>.corner"]),
    FeatureType("chamfer", "모서리를 비스듬히 깎는다",
                [EDGE_KEYS; FeatureKey("distance", "length", true, "", "모서리에서 깎는 거리")], ["<id>.<순서>.face", "<id>.corner"]),
    FeatureType("shell", "속을 파내어 두께가 같은 벽만 남긴다", SHELL_KEYS, ["<id>.inner.<바깥 면의 이름>", "<id>.rim"]),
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
