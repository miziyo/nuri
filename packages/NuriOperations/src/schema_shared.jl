# 여러 솔버가 함께 쓰는 케이스 키: 형상, 도형, 측정 점, 특징 지우기.

const PRIMITIVE_VARIANTS = ["sphere" => variant("center", "radius"),
                            "box" => variant("center", "size"),
                            "cylinder" => variant("center", "axis", "radius", "length")]

primitive_keys() = [
    choice("type", ["sphere", "box", "cylinder"], "도형의 종류"; required=true),
    vector3("center", "m", "가운데 점"),
    number("radius", "m", "반지름"; positive=true),
    vector3("size", "m", "x, y, z 변의 길이"; positive=true),
    vector3("axis", "", "원통 축의 방향"),
    number("length", "m", "원통의 길이"; positive=true),
]

"""
    shapes_key(name; extra=KeySpec[], required=false)

기본 도형 목록 `[[name]]`의 키. `extra`는 도형마다 더 받는 키다.
"""
shapes_key(name="shapes"; extra=KeySpec[], required=false) =
    tables(name, [primitive_keys(); choice("operation", ["union", "difference", "intersection"], "앞의 도형과 합치는 방법"; default="union"); extra],
           "기본 도형 목록. 적은 차례대로 합친다"; selector="type", variants=PRIMITIVE_VARIANTS, required=required)

file_geometry_keys() = [
    key("step", :string, "STEP CAD 파일의 경로 (프로젝트 폴더 기준). 길이 단위는 파일에서 읽는다"),
    number("step_tolerance", "m", "STEP 곡면을 삼각형으로 바꿀 때의 오차"; auto=true, default="auto", positive=true),
    key("stl", :string, "STL 파일의 경로 (프로젝트 폴더 기준)"),
    number("stl_scale", "", "STL의 길이에 곱할 값 (mm로 쓴 파일이면 0.001)"; default=1.0, positive=true),
]

geometry_key(; name="geometry", required=true, text="형상. step, stl, shapes 가운데 하나 이상을 적는다") =
    table(name, [file_geometry_keys(); shapes_key()], text; required=required)

region_key(text; required=false) = table("region", primitive_keys(), text; selector="type", variants=PRIMITIVE_VARIANTS, required=required)

protect_key() = tables("protect", [key("name", :string, "이름"); primitive_keys()], "특징을 지우지 않을 자리";
                       selector="type", variants=PRIMITIVE_VARIANTS)

defeaturing_key() = table("defeaturing", [
    choice("mode", ["off", "suggest", "auto"], "off: 끔, suggest: 지울 특징을 알려만 줌, auto: 지움"; default="suggest"),
    number("feature_radius", "m", "이보다 작은 특징을 찾는다"; auto=true, default="auto", positive=true),
    number("tolerance", "", "목표 값이 바뀌어도 되는 비율"; default=0.01, positive=true),
], "작은 구멍과 돌기 지우기")

probe_keys() = [key("name", :string, "이름"), vector3("point", "m", "재는 점"; required=true)]

vtk_key() = key("vtk", :string, "ParaView에서 볼 결과 파일의 경로")

faces_key(text="면 번호나 면 이름의 목록. `shape_inspect`로 본다. 이름은 크기를 바꿔도 남고 번호는 바뀔 수 있다"; required=false) =
    key("faces", :faces, text; required=required)

# 시간에 따라 변하는 값 (`NuriCore.signal_from_table`). `values_text`가 있으면 곱하는 수 (`factors`) 대신 값 자체 (`values`)를 적을 수 있다.
function time_profile_key(text::AbstractString; values_text=nothing)
    has_values = values_text !== nothing
    keys = [choice("type", ["sine", "table"], "시간에 따른 모양"; required=true),
            number("frequency_hz", "Hz", "진동수"; positive=true), number("amplitude", "", "흔들리는 폭"), number("mean", "", "평균"; default=1.0),
            key("times", :vector, "시각 목록. 마지막 시각 뒤에는 마지막 값을 쓴다" * (has_values ? ". 같은 시각을 두 번 적으면 그때 값이 갑자기 바뀐다" : ""); unit="s"),
            key("factors", :vector, "시각마다 곱하는 값"), key("repeat", :bool, "마지막 시각을 주기로 표를 되풀이한다. 첫 시각은 0, 첫 값과 마지막 값은 같아야 한다"; default=false)]
    sine = "sine" => variant("frequency_hz", "amplitude"; optional=["mean"])
    if !has_values
        return table("time_profile", keys, text; selector="type", variants=[sine, "table" => variant("times", "factors"; optional=["repeat"])])
    end
    return table("time_profile", [keys; key("values", :vector, values_text)], text; selector="type",
                 variants=[sine, "table" => variant("times"; optional=["repeat"], exactly_one=[["values", "factors"]])])
end
