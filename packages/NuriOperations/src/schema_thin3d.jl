# 얇은 부품 (막대로 된 뼈대)의 정적 구조 해석의 케이스 키.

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
], "단면과 재료가 같은 막대의 묶음"; required=true)

const POINT_NUMBERS_TEXT = "geometry.points의 점 번호 (첫 점이 1번)"

function register_thin_schemas!()
    keys = [
        table("geometry", [key("points", :points, "점의 좌표 목록. 막대는 점의 번호로 그린다"; required=true)], "두께 없는 선의 점"; required=true),
        thin_material_key("재료. 막대마다 [beam.material]을 모두 적으면 생략한다"; required=true, table_required=false),
        beam_key(),
        table("mesh", [number("element_size", "m", "막대를 나누는 길이. 끝의 값은 나누는 수와 무관하게 정확하다"; auto=true, default="auto", positive=true)], "요소 나누기"),
        tables("fixed", [
            key("points", :vector, POINT_NUMBERS_TEXT; required=true, positive=true),
            key("components", :strings, "묶을 방향. rx, ry, rz는 축 둘레의 회전이다"; default=["x", "y", "z", "rx", "ry", "rz"], choices=["x", "y", "z", "rx", "ry", "rz"]),
            vector3("displacement", "m", "묶은 방향의 정해진 변위"; default=[0.0, 0.0, 0.0]),
            vector3("rotation", "rad", "묶은 축 둘레의 정해진 회전"; default=[0.0, 0.0, 0.0]),
        ], "고정한 점"; required=true),
        tables("load", [
            key("points", :vector, POINT_NUMBERS_TEXT; positive=true),
            vector3("force", "N", "점들에 똑같이 나눠 주는 전체 힘"),
            vector3("torque", "N·m", "점들에 똑같이 나눠 주는 전체 모멘트. 화살표 방향은 오른손 규칙"),
            key("beam", :string, "길이에 고르게 힘을 줄 막대 묶음의 이름"),
            vector3("force_per_length", "N/m", "막대의 길이마다 주는 힘"),
        ], "하중"; exactly_one=[["points", "beam"]], needs=["beam" => ["force_per_length"], "force_per_length" => ["beam"], "force" => ["points"], "torque" => ["points"]]),
        table("body", [vector3("gravity", "m/s²", "중력 가속도"; default=[0.0, 0.0, 0.0])], "몸 전체에 주는 힘"),
        tables("point", [key("name", :string, "이름"), vector3("position", "m", "막대 위의 재는 점"; required=true)], "변위와 회전을 재는 점"),
        table("criteria", [number("safety_factor", "", "항복 강도가 최대 응력의 몇 배여야 하고, 좌굴 하중이 미는 힘의 몇 배여야 하는지"; default=DEFAULT_SAFETY_FACTOR, positive=true)],
              "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        table("output", [vtk_key()], "결과 파일"),
    ]
    register_case_schemas!("thin3d_static", [CaseSchema("thin3d_static", "", "막대로 된 뼈대와 트러스의 정적 구조 해석. 두께 없는 선과 단면의 크기로 적는다: 변위, 막대의 힘과 응력, 받침의 힘, 눌린 막대의 좌굴 확인",
                                                        keys, "examples/structural_tutorials/slender_beams.toml")])
end
