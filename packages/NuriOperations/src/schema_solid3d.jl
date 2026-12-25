# 구조 해석 (정적, 고유 진동, 흔들림, 접촉)의 케이스 키.

const SOLID_FACES = ["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"]

solid_selector_keys() = [
    faces_key(),
    choice("face", SOLID_FACES, "형상을 감싼 상자의 면에 닿은 표면"),
    choice("axis", ["x", "y", "z"], "면을 자르는 축. `value`와 함께 쓴다"),
    number("value", "m", "그 축의 좌표"),
    vector3("region_min", "m", "면에서 쓸 구역의 작은 쪽 꼭짓점 (`face`나 `axis`와 함께)"),
    vector3("region_max", "m", "면에서 쓸 구역의 큰 쪽 꼭짓점"),
    key("edge", :points, "면 대신 표면의 선분: 양 끝의 두 점. 점을 더 적으면 차례로 잇는 꺾은선이다. 그 둘레의 응력은 이론에서 무한대다"),
    vector3("point", "m", "면 대신 표면의 점 하나. 그 둘레의 응력은 이론에서 무한대다"),
    key("part", :string, "부품 이름 (부품이 여럿일 때)"),
]

const SOLID_SELECTORS = ["faces", "face", "axis", "edge", "point"]

const SOLID_SELECTOR_NEEDS = ["axis" => ["value"], "value" => ["axis"], "region_min" => ["region_max"], "region_max" => ["region_min"]]

solid_material_key(; density_required=false, required=true, table_required=required, with_plasticity=false, text="재료") = table("material", [
    number("youngs_modulus", "Pa", "영률 E"; required=required, positive=true),
    number("poisson_ratio", "", "푸아송 비 ν (0.5 미만)"; required=required),
    number("density", "kg/m³", density_required ? "밀도" : "밀도 (중력, 회전, 진동에 필요)"; required=required && density_required, positive=true),
    number("thermal_expansion", "1/K", "선팽창 계수. [temperature]에 필요"),
    key("name", :string, "재질의 이름. 풀이에는 쓰지 않는다"),
    number("yield_strength", "Pa", "항복 강도. 풀이에는 쓰지 않고 결과를 판정할 때 쓴다"; positive=true),
    number("tensile_strength", "Pa", "인장 강도. 풀이에는 쓰지 않고 피로를 판정할 때 쓴다"; positive=true),
    choice("fatigue_group", ["steel", "stainless_steel", "aluminium"], "피로 강도를 구하는 재질 묶음: 압연한 강, 스테인리스강, 알루미늄. `tensile_strength`와 함께 쓴다"),
    number("surface_roughness", "m", "표면 거칠기 Rz. 거칠수록 피로 강도가 작다. 기본값은 압연한 그대로의 표면"; default=200e-6, positive=true),
    number("fatigue_strength", "Pa", "시험한 피로 강도 (평균 응력이 0일 때 견디는 응력의 크기). 적으면 인장 강도와 표면 거칠기 대신 쓴다"; positive=true),
    (with_plasticity ? plastic_material_keys() : KeySpec[])...,
], text; required=table_required, needs=with_plasticity ? ["plastic_strain" => ["plastic_stress"]] : Pair{String, Vector{String}}[])

plastic_limit_key() = number("plastic_strain", "", "소성을 풀었을 때 넘으면 안 되는 소성 변형률"; default=DEFAULT_PLASTIC_LIMIT, positive=true)

plastic_material_keys() = [
    key("plastic_stress", :vector, "소성 (영구 변형)을 풀 때의 항복 응력들. 첫 값은 항복이 시작되는 응력이다. 점 사이는 직선이고 마지막 값 뒤에서는 일정하다. 큰 변형에서는 진응력"; unit="Pa", positive=true),
    key("plastic_strain", :vector, "plastic_stress의 값마다의 소성 변형률. 첫 값은 0이다. 값이 하나면 생략한다"; default=[0.0]),
]

solid_mesh_key(text="격자. 비워 두면 툴이 정한다"; max_dofs_key=key("max_dofs", :integer, "자유도의 한도"; default=300000, positive=true)) = table("mesh", [
    number("element_size", "m", "요소의 크기"; auto=true, default="auto", positive=true),
    key("subdivision_depth", :integer, "잘린 요소의 적분을 나누는 깊이"; default=2),
    number("fictitious_weight", "", "요소의 빈 자리에 둔 강성의 비율. 요소보다 아주 얇은 판의 선형 해석과 좌굴에서는 1e-6으로 줄이면 더 정확하다"; default=NuriSolid3D.DEFAULT_FICTITIOUS_WEIGHT, positive=true),
    max_dofs_key,
    key("stress_refinement", :bool, "최대 응력 근처의 요소를 자동으로 나누기. 여기서는 켤 수 없다"; auto=true, default="auto"),
], text)

refined_mesh_key() = table("mesh", [
    number("element_size", "m", "요소의 크기"; auto=true, default="auto", positive=true),
    key("subdivision_depth", :integer, "잘린 요소의 적분을 나누는 깊이"; default=2),
    number("fictitious_weight", "", "요소의 빈 자리에 둔 강성의 비율. 요소보다 아주 얇은 판의 선형 해석과 좌굴에서는 1e-6으로 줄이면 더 정확하다"; default=NuriSolid3D.DEFAULT_FICTITIOUS_WEIGHT, positive=true),
    key("stress_refinement", :bool, "최대 응력 근처를 나눠 다시 푼다. 자동: 요소 크기가 자동이면 켠다. 부품이 여럿이면 접촉이 모두 붙임일 때만 켠다"; auto=true, default="auto"),
    number("stress_tolerance", "", "최대 응력이 이 비율보다 적게 바뀌면 멈춘다"; default=0.03, positive=true),
    key("max_refinements", :integer, "나누는 횟수의 한도"; default=4),
    key("max_dofs", :integer, "자유도의 한도"; default=300000, positive=true),
    number("singular_distance", "m", "응력이 끝없이 커지는 자리에서 뺄 거리"; auto=true, default="auto", positive=true),
], "격자. 비워 두면 툴이 정한다")

solid_fixed_key() = tables("fixed", [
    solid_selector_keys();
    key("components", :strings, "묶을 방향. [\"normal\"]이면 면의 법선 방향만 잡고 면을 따라 미끄러지게 둔다 (기울어진 대칭면, 구멍 속의 핀)"; default=["x", "y", "z"], choices=["x", "y", "z", "normal"]);
    vector3("displacement", "m", "묶은 방향의 정해진 변위"; default=[0.0, 0.0, 0.0])
], "고정한 면"; exactly_one=[SOLID_SELECTORS], needs=SOLID_SELECTOR_NEEDS)

function solid_load_key(; with_steady=false)
    keys = [
        solid_selector_keys();
        vector3("force", "N", "면 전체에 고르게 주는 힘");
        vector3("traction", "Pa", "면적당 힘");
        number("pressure", "Pa", "누르는 압력. 음수면 당긴다");
        vector3("torque", "N·m", "면 전체에 주는 토크 (비틀림이나 굽힘 모멘트). 화살표 방향은 오른손 규칙");
        vector3("torque_center", "m", "토크를 재는 중심. 비워 두면 면의 넓이 중심")
    ]
    if with_steady
        push!(keys, key("steady", :bool, "참이면 흔들리지 않는 일정한 하중"; default=false))
    end
    return tables("load", keys, "하중"; exactly_one=[SOLID_SELECTORS, ["force", "traction", "pressure", "torque"]],
                  needs=[SOLID_SELECTOR_NEEDS; "torque_center" => ["torque"]])
end

function solid_body_key(; with_steady=false, with_rotation=false)
    keys = [vector3("gravity", "m/s²", "중력 가속도"; default=[0.0, 0.0, 0.0])]
    if with_steady
        push!(keys, key("steady", :bool, "참이면 흔들리지 않는 일정한 중력"; default=false))
    end
    if with_rotation
        append!(keys, [number("rotation_speed", "rad/s", "도는 빠르기 (분당 회전수 × 2π / 60). 원심력을 준다. 고유 진동에서는 코리올리 힘도 넣고, 고정한 면도 함께 돈다고 본다. 부품 하나만"; default=0.0),
                       vector3("rotation_axis", "", "도는 축의 방향"; default=[0.0, 0.0, 1.0]),
                       vector3("rotation_center", "m", "도는 축 위의 점"; default=[0.0, 0.0, 0.0])])
    end
    return table("body", keys, "몸 전체에 주는 힘")
end

solid_temperature_key() = table("temperature", [
    number("rise", "K", "응력이 없던 때보다 오른 온도. 식었으면 음수"; default=0.0),
    vector3("gradient", "K/m", "자리에 따라 온도가 바뀌는 기울기"; default=[0.0, 0.0, 0.0]),
    number("radial_gradient", "K/m", "축에서 멀어질 때의 온도 기울기"; default=0.0),
    vector3("axis", "", "radial_gradient의 축 방향"; default=[0.0, 0.0, 1.0]),
    vector3("center", "m", "기울기의 기준점이자 축 위의 점"; default=[0.0, 0.0, 0.0]),
    key("heat_case", :string, "온도를 풀 3D 열전도 케이스 (.toml)의 경로. 같은 형상을 같은 자리에 둔다. reference가 있어야 하고 rise, gradient와 함께 쓰지 않는다"),
    number("reference", "K", "heat_case를 쓸 때 응력이 없던 온도"),
    number("time", "s", "heat_case가 비정상일 때 온도를 가져올 시각. 없으면 마지막 시각"),
], "온도 변화 (열팽창). 재료에 thermal_expansion을 적는다")

solid_point_key() = tables("point", [key("name", :string, "이름"), vector3("position", "m", "재는 점"; required=true), key("part", :string, "부품 이름 (부품이 여럿일 때)")],
                           "변위와 응력의 여섯 성분을 재는 점")

solid_section_key() = tables("section", [
    key("name", :string, "이름"), vector3("position", "m", "자르는 평면 위의 점"; required=true),
    vector3("normal", "", "자르는 평면의 법선. 이쪽의 재료가 반대쪽을 당기는 힘을 낸다"; required=true),
    key("pieces", :string, "평면이 부품을 여러 조각으로 자를 때: nearest는 점에 가장 가까운 조각, all은 모두"; default="nearest", choices=collect(NuriSolid3D.SECTION_PIECES)),
    key("part", :string, "부품 이름 (부품이 여럿일 때)"),
], "부품을 자른 단면에 걸리는 힘과 모멘트를 재는 평면")

solid_goal_key() = table("goal", [
    choice("type", ["displacement", "stress_pnorm"], "관심 값의 종류"; default="displacement"),
    region_key("값을 재는 구역"; required=true),
    key("name", :string, "이름"),
    vector3("direction", "", "변위를 재는 방향"),
    number("exponent", "", "응력 평균의 지수"; default=8, positive=true),
], "특징을 지울 때 지킬 관심 값"; selector="type",
    variants=["displacement" => variant("direction"), "stress_pnorm" => variant(; optional=["exponent"])])

solid_criteria_key(more...) = table("criteria", [number("safety_factor", "", "항복 강도가 최대 응력의 몇 배여야 하는지"; default=1.5, positive=true); more...], "결과를 판정하는 기준. 풀이에는 쓰지 않는다")

on_off_key(name, text; default="auto") = choice(name, ["auto", "off", "on"], text; default=default)

nonlinear_keys() = [
    on_off_key("geometric_nonlinearity", "큰 변형 해석. 자동: 선형 해로 판정한다"),
    number("nonlinearity_tolerance", "", "선형 해의 오차가 이보다 크면 큰 변형으로 푼다"; default=0.01, positive=true),
]

penalty_key() = number("penalty_factor", "", "고정 면을 붙잡는 벌칙 계수"; default=1e4, positive=true)

# `with_plasticity`면 부품마다 소성을 풀 수 있다 (정적 접촉 해석).
assembly_keys(; with_plasticity=false) = [
    tables("part", [
        key("name", :string, "부품 이름. geometry를 적으면 꼭 적는다"),
        key("solid", :name_or_number, "[geometry]의 STEP에 든 솔리드의 이름이나 번호"),
        geometry_key(; required=false, text="이 부품의 형상"),
        solid_material_key(; required=false, with_plasticity=with_plasticity),
        solid_mesh_key("이 부품의 격자"),
    ], "부품. STEP 하나에 솔리드가 여럿이면 생략할 수 있다"; exactly_one=[["geometry", "solid"]], needs=["geometry" => ["name"]]),
    tables("contact", [
        key("parts", :strings, "맞닿은 두 부품의 이름"; required=true, count=2),
        choice("type", ["frictionless", "friction", "bonded", "none"],
               "frictionless: 밀기만, friction: 밀기와 마찰, bonded: 붙음, none: 잇지 않음"; required=true),
        number("friction_coefficient", "", "마찰 계수"),
        number("search_distance", "m", "이보다 먼 표면은 잇지 않는다"; auto=true, default="auto", positive=true),
        number("gap_tolerance", "m", "이보다 작은 틈은 0으로 본다"; auto=true, default="auto"),
        number("penalty_factor", "", "접촉 벌칙 계수"; positive=true),
    ], "부품 사이의 접촉. 적지 않은 맞닿은 부품은 붙인다"; selector="type",
        variants=["frictionless" => variant(), "friction" => variant("friction_coefficient"), "bonded" => variant(), "none" => variant()]),
    tables("bolt", [
        key("part", :string, "볼트인 부품"; required=true),
        number("force", "N", "조이는 힘"; required=true),
        vector3("axis", "", "볼트 축의 방향"; auto=true, default="auto"),
        vector3("section_point", "m", "볼트를 자를 면 위의 점"; auto=true, default="auto"),
    ], "볼트"),
]

contact_analysis_keys() = [
    key("load_factors", :vector, "하중을 나눠 주는 차례 (마지막 값이 결과다)"; default=[1.0]),
    key("find_contacts", :bool, "적지 않은 맞닿은 부품을 찾아 붙인다"; auto=true, default="auto"),
    number("displacement_tolerance", "", "요소를 줄였을 때 변위가 바뀌어도 되는 비율"; default=0.02, positive=true),
]

load_stress_key() = on_off_key("load_stress", "하중의 응력이 진동수를 바꾸는 효과")

const SOLID_NEEDS_SHAPE = "형상. 부품을 [[part]]로 모두 적으면 생략한다"

# 부품이 여럿일 수 있는 솔버의 재료: 부품마다 [part.material]이 있으면 생략한다.
shared_material_key(; density_required=false, with_plasticity=false) =
    solid_material_key(; density_required=density_required, table_required=false, with_plasticity=with_plasticity, text="재료. 부품마다 [part.material]을 적으면 생략한다")

function register_solid_schemas!()
    output = table("output", [vtk_key()], "결과 파일")
    static_keys = [
        geometry_key(), solid_material_key(; with_plasticity=true), refined_mesh_key(), solid_fixed_key(), solid_load_key(), solid_body_key(; with_rotation=true),
        solid_temperature_key(), solid_point_key(), solid_section_key(),
        table("analysis", [
            nonlinear_keys();
            key("load_factors", :vector, "소성: 하중을 차례로 바꿀 배율. [1.0, 0.0]이면 하중을 준 뒤 없앤다 (남은 변형과 응력을 본다)"; default=[1.0]);
            key("load_steps", :integer, "소성: 처음에 하중을 나눌 수. 그 뒤에는 툴이 바꾼다"; default=10, positive=true);
            on_off_key("buckling_check", "좌굴 하중 계수를 구한다");
            key("buckling_mode_count", :integer, "구할 좌굴 하중 계수의 수"; default=1, positive=true);
            number("max_buckling_load_factor", "", "이보다 큰 좌굴 하중 계수는 찾지 않는다"; default=NuriSolid3D.BUCKLING_SEARCH_LIMIT, positive=true);
            penalty_key()
        ], "해석 방법"),
        solid_criteria_key(plastic_limit_key()), solid_goal_key(), defeaturing_key(), protect_key(), output,
    ]
    modal_keys = [
        geometry_key(; required=false, text=SOLID_NEEDS_SHAPE), shared_material_key(; density_required=true), solid_mesh_key(),
        solid_fixed_key(), solid_load_key(), solid_body_key(; with_rotation=true), solid_temperature_key(),
        table("criteria", [
            number("avoid_frequency", "Hz", "부품을 흔드는 진동수. 도는 기계는 분당 회전수 / 60이다. 도는 부품은 서 있는 사람이 보는 진동수와 견준다"; positive=true),
            number("frequency_margin", "", "고유 진동수가 그 진동수에서 떨어져야 하는 비율"; default=0.2, positive=true),
        ], "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        table("analysis", [
            key("mode_count", :integer, "구할 진동수의 개수"; default=6, positive=true);
            number("frequency_tolerance", "", "요소를 줄였을 때 진동수가 바뀌어도 되는 비율"; default=0.01, positive=true);
            load_stress_key(); nonlinear_keys(); penalty_key(); contact_analysis_keys()
        ], "해석 방법"),
        assembly_keys()..., output,
    ]
    harmonic_keys = [
        geometry_key(; required=false, text=SOLID_NEEDS_SHAPE), shared_material_key(; density_required=true), refined_mesh_key(),
        solid_fixed_key(), solid_load_key(; with_steady=true), solid_body_key(; with_steady=true),
        table("analysis", [
            key("frequency_range", :vector, "흔드는 진동수의 범위 [처음, 끝]"; unit="Hz", count=2, required=true);
            number("damping_ratio", "", "감쇠비. 자동: 0.02"; auto=true, default="auto", positive=true);
            number("response_tolerance", "", "요소를 줄였을 때 응답이 바뀌어도 되는 비율"; default=0.02, positive=true);
            load_stress_key(); nonlinear_keys(); penalty_key(); contact_analysis_keys()
        ], "해석 방법"; required=true),
        table("criteria", [number("safety_factor", "", "항복 강도와 피로 강도가 흔들릴 때의 최대 응력의 몇 배여야 하는지"; default=1.5, positive=true),
                           number("shaking_time", "s", "흔드는 시간. 비워 두면 끝없이 흔들어도 견뎌야 한다"; positive=true)], "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        table("base", [vector3("acceleration", "m/s²", "바닥을 흔드는 가속도의 크기"; required=true)], "바닥 흔들기"),
        tables("point", [key("name", :string, "이름"), vector3("position", "m", "재는 점"; required=true), key("part", :string, "부품 이름")],
               "응답을 재는 점"),
        assembly_keys()...,
        table("output", [vtk_key(), key("csv", :string, "진동수마다의 응답을 적을 CSV의 경로")], "결과 파일"),
    ]
    random_keys = [
        geometry_key(; required=false, text=SOLID_NEEDS_SHAPE), shared_material_key(; density_required=true), refined_mesh_key(), solid_fixed_key(), solid_load_key(), solid_body_key(),
        table("base", [
            vector3("direction", "", "바닥을 흔드는 방향"; required=true),
            key("acceleration_spectrum", :pairs, "바닥 가속도의 세기 (한쪽 파워 스펙트럼 밀도)의 표 [[진동수, 세기], ...]. 진동수는 Hz이고 점점 커진다. 세기가 g²/Hz이면 9.80665²을 곱한다. 점 사이는 두 축이 모두 로그인 직선이고, 표 밖은 0이다";
                unit="Hz, (m/s²)²/Hz", required=true, positive=true),
        ], "바닥 흔들기"; required=true),
        table("analysis", [
            number("damping_ratio", "", "감쇠비. 자동: 0.02"; auto=true, default="auto", positive=true);
            number("response_tolerance", "", "요소를 줄였을 때 응답이 바뀌어도 되는 비율"; default=0.02, positive=true);
            load_stress_key(); nonlinear_keys(); penalty_key(); contact_analysis_keys()
        ], "해석 방법"),
        table("criteria", [number("safety_factor", "", "항복 강도와 피로 강도가 흔들릴 때의 응력의 몇 배여야 하는지"; default=1.5, positive=true),
                           number("shaking_time", "s", "흔드는 시간. 없으면 피로를 판정하지 않고 견디는 시간만 알린다"; positive=true)], "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        tables("point", [key("name", :string, "이름"), vector3("position", "m", "재는 점"; required=true)], "응답을 재는 점"),
        assembly_keys()...,
        table("output", [key("csv", :string, "진동수마다의 세기를 적을 CSV의 경로")], "결과 파일"),
    ]
    contact_dofs_key = key("max_dofs", :integer, "모든 부품의 자유도 합의 한도. 마찰, 볼트, 소성이 있으면 기본값이 $(NuriSolid3D.DEFAULT_FRICTION_DOFS)이다";
                           default=NuriSolid3D.DEFAULT_ASSEMBLY_DOFS, positive=true)
    contact_keys = [
        geometry_key(; required=false, text=SOLID_NEEDS_SHAPE), shared_material_key(; with_plasticity=true), solid_mesh_key(; max_dofs_key=contact_dofs_key), solid_fixed_key(), solid_load_key(), solid_body_key(; with_rotation=true),
        solid_temperature_key(), solid_point_key(), solid_section_key(),
        table("analysis", [on_off_key("geometric_nonlinearity", "큰 변형 해석. 접촉을 변형한 자리에서 다시 찾는다. 마찰, 볼트, 소성이 있으면 쓸 수 없다. 자동: 작은 변형의 해로 판정한다");
                           contact_analysis_keys(); penalty_key()], "해석 방법"),
        solid_criteria_key(plastic_limit_key()), assembly_keys(; with_plasticity=true)..., output,
    ]
    register_case_schemas!("solid3d_static", [CaseSchema("solid3d_static", "", "부품 하나의 정적 구조 해석: 변위, 응력, 좌굴, 큰 변형",
                                                         static_keys, "examples/solid3d/plate_hole_pull.toml")])
    register_case_schemas!("solid3d_modal", [CaseSchema("solid3d_modal", "", "고유 진동수와 진동 모양 (부품 하나 또는 여럿)",
                                                        modal_keys, "examples/solid3d/plate_hole_vibration.toml")])
    register_case_schemas!("solid3d_harmonic", [CaseSchema("solid3d_harmonic", "", "일정한 진동수로 흔들 때의 변위와 응력 (부품 하나 또는 여럿)",
                                                           harmonic_keys, "examples/solid3d/plate_hole_shake.toml")])
    register_case_schemas!("solid3d_random", [CaseSchema("solid3d_random", "", "차량이나 운송처럼 불규칙하게 흔들 때의 변위와 응력의 1σ, 피로 (부품 하나 또는 여럿). 하중은 모두 일정한 하중이다",
                                                         random_keys, "examples/solid3d/plate_hole_random.toml")])
    register_case_schemas!("solid3d_contact", [CaseSchema("solid3d_contact", "", "맞닿은 부품 여럿의 정적 구조 해석: 접촉, 마찰, 볼트, 억지 끼움",
                                                          contact_keys, "examples/solid3d/bolted_plates.toml")])
end
