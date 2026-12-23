# 모델 파일에 쓸 수 있는 작업 (feature)과 그 키를 한곳에 적는다. 검사와 안내가 같은 표를 쓴다.

"""
    FeatureKey(name, required, default, description)

작업의 키 하나. `default`는 안내에 보여 줄 기본값의 글이다.
"""
struct FeatureKey
    name::String
    required::Bool
    default::String
    description::String
end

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

const EXTRUDE_KEYS = [
    FeatureKey("operation", false, "\"add\"", "\"add\": 살을 더한다. \"cut\": 파낸다"),
    FeatureKey("plane", false, "", "스케치 평면 \"xy\", \"xz\", \"yz\". `plane`과 `face` 가운데 하나를 쓴다"),
    FeatureKey("offset", false, "0", "`plane`에서 스케치까지의 거리 (길이)"),
    FeatureKey("face", false, "", "스케치를 놓을 평평한 면의 이름. 좌표는 모델의 좌표다 (법선이 z면 x, y. y면 x, z. x면 y, z)"),
    FeatureKey("lines", false, "", "닫힌 윤곽. 선마다 {id, to = [가로, 세로]}. 첫 선은 마지막 선의 끝에서 시작한다. 원호는 지나는 점 `through`를 더한다"),
    FeatureKey("rectangle", false, "", "{corner = [가로, 세로], size = [가로, 세로]}. 변의 id는 bottom, right, top, left"),
    FeatureKey("circle", false, "", "{center = [가로, 세로], diameter = 길이}. 옆면의 id는 round"),
    FeatureKey("distance", true, "", "돌출 길이. 파낼 때는 \"through\" (끝까지)도 된다"),
    FeatureKey("direction", false, "\"auto\"", "`plane`: \"positive\", \"negative\", \"both\" (양쪽 절반씩). `face`: \"outward\", \"inward\", \"both\". 자동: 평면은 positive, 면에 더하면 outward, 면을 파내면 inward"),
]

const HOLE_KEYS = [
    FeatureKey("face", true, "", "구멍을 뚫을 평평한 면의 이름"),
    FeatureKey("at", true, "", "구멍 중심의 목록 [[가로, 세로], ...]. 좌표는 모델의 좌표다 (`extrude`의 `face`와 같다)"),
    FeatureKey("diameter", true, "", "지름"),
    FeatureKey("depth", false, "\"through\"", "깊이. \"through\"는 그 방향의 살을 끝까지 뚫는다"),
]

const EDGE_KEYS = [
    FeatureKey("between", false, "", "모서리를 이루는 두 면의 이름 [[면, 면], ...]"),
    FeatureKey("around", false, "", "둘레의 모서리를 모두 고를 면의 이름 [면, ...]"),
]

const FEATURE_TYPES = [
    FeatureType("extrude", "윤곽을 그려 곧게 밀어 낸다. 살을 더하거나 파낸다", EXTRUDE_KEYS,
                ["<id>.side.<선 id>", "<id>.start", "<id>.end"]),
    FeatureType("hole", "면에 둥근 구멍을 뚫는다", HOLE_KEYS, ["<id>.<순서>.wall", "<id>.<순서>.floor"]),
    FeatureType("fillet", "모서리를 둥글게 한다",
                [EDGE_KEYS; FeatureKey("radius", true, "", "반지름")], ["<id>.<순서>.face", "<id>.corner"]),
    FeatureType("chamfer", "모서리를 비스듬히 깎는다",
                [EDGE_KEYS; FeatureKey("distance", true, "", "모서리에서 깎는 거리")], ["<id>.<순서>.face", "<id>.corner"]),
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
