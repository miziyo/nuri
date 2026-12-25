# 얇은 부품 (막대와 껍질)의 정적 구조 해석의 케이스 키.

const BEAM_SECTION_VARIANTS = ["circle" => variant("diameter"), "pipe" => variant("diameter", "thickness"), "rectangle" => variant("width", "height")]

beam_section_key() = table("section", [
    choice("shape", ["circle", "pipe", "rectangle"], "단면의 모양"; required=true),
    number("diameter", "m", "바깥지름"; positive=true),
    number("thickness", "m", "관의 벽 두께"; positive=true),
    number("width", "m", "가로 (up에 수직인 변)"; positive=true),
    number("height", "m", "세로 (up에 나란한 변)"; positive=true),
], "단면"; required=true, selector="shape", variants=BEAM_SECTION_VARIANTS)

thin_material_key(text; required::Bool, table_required::Bool=required) = table("material", [
    number("youngs_modulus", "Pa", "영률 E"; required=required, positive=true),
    number("poisson_ratio", "", "푸아송 비 ν (0.5 미만)"; required=required),
    number("density", "kg/m³", "밀도 (중력에 필요)"; positive=true),
    key("name", :string, "재질의 이름. 풀이에는 쓰지 않는다"),
    number("yield_strength", "Pa", "항복 강도. 풀이에는 쓰지 않고 결과를 판정할 때 쓴다"; positive=true),
], text; required=table_required)

beam_key() = tables("beam", [
    key("name", :string, "막대 묶음의 이름"),
    key("lines", :pairs, "막대마다 두 끝의 점 번호 [[1, 2], [2, 3]]. 막대의 중간에 다른 점이 놓이면 거기서도 이어진다"; required=true, positive=true),
    beam_section_key(),
    vector3("up", "", "단면의 세로 방향. 적지 않으면 z이고, 막대가 z와 나란하면 x다"),
    choice("joints", ["rigid", "pinned"], "rigid: 용접처럼 굳게 이음, pinned: 두 끝이 핀 (트러스). 핀 막대는 당기거나 미는 힘만 버틴다"; default="rigid"),
    thin_material_key("이 막대의 재료. 적지 않은 값은 전체의 [material]을 쓴다"; required=false),
], "단면과 재료가 같은 막대의 묶음")

thickness_key(; required::Bool=false) = number("thickness", "m", "두께"; required=required, positive=true)
behavior_key() = choice("behavior", ["elastic", "tension_only", "compression_only"],
                        "elastic: 양쪽으로 버팀, tension_only: 당길 때만 버팀 (주름지는 얇은 막), compression_only: 밀 때만 버팀 (금 간 콘크리트)"; default="elastic")

shell_key() = tables("shell", [
    key("name", :string, "껍질의 이름"),
    key("corners", :quads, "사각형마다 네 꼭짓점의 점 번호 [[1, 2, 3, 4]]. 두께의 가운데 면이다. 점을 도는 차례의 오른손 방향이 법선 (위쪽)이다. 이웃한 사각형은 변 전체를 함께 써야 이어진다"; positive=true),
    table("cylinder", [
        vector3("start", "m", "한쪽 끝의 가운데 점"; required=true),
        vector3("stop", "m", "다른 쪽 끝의 가운데 점"; required=true),
        number("radius", "m", "두께의 가운데까지의 반지름"; required=true, positive=true),
    ], "관. 법선은 바깥쪽이다. 두 끝은 막히지 않았다"),
    thickness_key(),
    behavior_key(),
    thin_material_key("이 껍질의 재료. 적지 않은 값은 전체의 [material]을 쓴다"; required=false),
    tables("layer", [thickness_key(; required=true), behavior_key(), thin_material_key("이 층의 재료. 적지 않은 값은 껍질의 재료를 쓴다"; required=false)],
           "쌓은 층. 첫 층이 법선 쪽 (위)이다"),
], "두께와 재료가 같은 껍질"; exactly_one=[["corners", "cylinder"], ["thickness", "layer"]])

# 받치거나 힘을 줄 자리. 한 가지만 적는다.
const PLACE_NAMES = ["points", "edges", "shells", "ends"]
place_keys() = [
    key("points", :vector, "geometry.points의 점 번호 (첫 점이 1번)"; positive=true),
    key("edges", :pairs, "껍질의 변마다 두 끝의 점 번호 [[1, 2]]"; positive=true),
    key("shells", :strings, "껍질의 이름 (면 전체)"),
    key("ends", :strings, "관의 끝: \"이름.start\"나 \"이름.stop\""),
]

function register_thin_schemas!()
    keys = [
        table("geometry", [key("points", :points, "점의 좌표 목록. 막대와 껍질은 점의 번호로 그린다"; required=true)], "두께 없는 선과 면의 점"; required=true),
        thin_material_key("재료. 막대와 껍질마다 재료를 모두 적으면 생략한다"; required=true, table_required=false),
        beam_key(),
        shell_key(),
        table("mesh", [number("element_size", "m", "요소의 크기. 껍질이 있을 때 \"auto\"는 최대 변위가 1 %보다 적게 바뀔 때까지 줄인다. 막대만 있으면 끝의 값은 나누는 수와 무관하게 정확하다";
                              auto=true, default="auto", positive=true)], "요소 나누기"),
        tables("fixed", [
            place_keys();
            key("components", :strings, "묶을 방향. rx, ry, rz는 축 둘레의 회전이다"; default=["x", "y", "z", "rx", "ry", "rz"], choices=["x", "y", "z", "rx", "ry", "rz"]);
            vector3("displacement", "m", "묶은 방향의 정해진 변위"; default=[0.0, 0.0, 0.0]);
            vector3("rotation", "rad", "묶은 축 둘레의 정해진 회전"; default=[0.0, 0.0, 0.0])
        ], "고정한 자리"; required=true, exactly_one=[PLACE_NAMES]),
        tables("load", [
            place_keys();
            vector3("force", "N", "자리에 나눠 주는 전체 힘. 점들에는 똑같이, 변과 면에는 고르게 나눈다");
            vector3("torque", "N·m", "자리에 나눠 주는 전체 모멘트. 화살표 방향은 오른손 규칙");
            number("pressure", "Pa", "껍질을 법선의 반대 방향으로 미는 압력");
            key("beam", :string, "길이에 고르게 힘을 줄 막대 묶음의 이름");
            vector3("force_per_length", "N/m", "막대의 길이마다 주는 힘")
        ], "하중"; exactly_one=[[PLACE_NAMES; "beam"]], at_most_one=[["force", "pressure"], ["torque", "pressure"], ["force", "beam"], ["torque", "beam"]],
               needs=["beam" => ["force_per_length"], "force_per_length" => ["beam"], "pressure" => ["shells"]]),
        tables("contact", [key("first", :string, "껍질의 이름"; required=true), key("second", :string, "다른 껍질의 이름. 이쪽의 요소를 더 작게 나눈다"; required=true)],
               "서로 밀 수만 있는 두 껍질. 마찰이 없고, 옆으로 많이 미끄러지는 접촉에는 맞지 않는다"),
        table("body", [vector3("gravity", "m/s²", "중력 가속도"; default=[0.0, 0.0, 0.0])], "몸 전체에 주는 힘"),
        tables("point", [key("name", :string, "이름"), vector3("position", "m", "막대나 껍질 위의 재는 점"; required=true)], "변위와 회전, 껍질의 응력을 재는 점"),
        tables("reinforcement", [
            key("shell", :string, "철근 콘크리트 껍질의 이름"; required=true),
            number("yield_stress", "Pa", "철근의 설계 항복 응력"; required=true, positive=true),
            number("compressive_strength", "Pa", "콘크리트의 설계 압축 강도"; required=true, positive=true),
            number("friction_angle_deg", "도", "콘크리트의 안쪽 마찰각 (Mohr–Coulomb)"; default=30.0),
            vector3("direction", "", "첫 철근의 방향. 둘째 철근은 면 안에서 이것에 수직이다. 적지 않으면 x (면이 x에 수직이면 y)"),
        ], "콘크리트가 당기는 힘을 버티지 않을 때 필요한 철근의 넓이 비율을 셈한다. 풀이에는 쓰지 않는다"),
        table("criteria", [number("safety_factor", "", "항복 강도가 최대 응력의 몇 배여야 하고, 좌굴 하중이 미는 힘의 몇 배여야 하는지"; default=DEFAULT_SAFETY_FACTOR, positive=true)],
              "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        table("output", [vtk_key()], "결과 파일"),
    ]
    register_case_schemas!("thin3d_static", [CaseSchema("thin3d_static", "", "얇은 부품의 정적 구조 해석. 두께 없는 선 (막대, 트러스)과 면 (판, 관, 막)을 그리고 단면의 크기와 두께를 숫자로 적는다: " *
                                                        "변위, 막대의 힘과 응력, 껍질의 응력, 받침의 힘, 껍질끼리의 접촉, 눌린 막대의 좌굴 확인. 작은 변형만 본다",
                                                        keys, "examples/structural_tutorials/slender_beams.toml")])
end
