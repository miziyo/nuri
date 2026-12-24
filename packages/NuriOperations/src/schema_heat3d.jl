# 3D 열전도 (정상, 비정상)의 케이스 키.

heat_boundary_keys(; transient::Bool) = [
    [choice("kind", ["temperature", "heat_flux", "convection", "radiation", "cavity_radiation"],
            "조건의 종류. radiation은 주위로 나가는 복사열, cavity_radiation은 면끼리 주고받는 복사열이다"; required=true),
     key("part", :string, "부품 이름 (부품이 여럿일 때). STEP 조립품의 faces는 조립품 전체의 면 번호이고, 그때는 part를 적지 않아도 된다. 자기 형상이 있는 부품의 faces는 그 부품의 면 번호다"),
     faces_key(),
     region_key("이 도형 안에 든 표면"),
     number("temperature", "K", "정해진 온도"),
     number("flux", "W/m²", "들어오는 열유속 (몸으로 들어가면 양수)"),
     number("h", "W/(m² K)", "열전달 계수. 복사에 함께 적으면 같은 주위 온도의 대류도 준다"),
     number("emissivity", "", "방사율 ε (0보다 크고 1까지)"; positive=true),
     key("cavity", :string, "공동의 이름 (cavity_radiation). 이름이 같은 면끼리 복사열을 주고받는다"; default="cavity"),
     number("ambient", "K", "주위 온도. cavity_radiation에 적으면 다른 면이 보이지 않는 방향으로 이 온도의 주위와 주고받는다. 적지 않으면 닫힌 공동이다")];
    transient ? [time_profile_key("시간에 따라 변하는 조건. 온도, 대류, 복사에는 temperature나 ambient 대신 values (K)로, 열유속에는 flux에 곱하는 factors로 적는다";
                                  values_text="시각마다의 온도 (K)")] : KeySpec[]
]

heat_variants(; transient::Bool) = transient ?
    ["temperature" => variant(; exactly_one=[["temperature", "time_profile"]]), "heat_flux" => variant("flux"; optional=["time_profile"]),
     "convection" => variant("h"; exactly_one=[["ambient", "time_profile"]]),
     "radiation" => variant("emissivity"; exactly_one=[["ambient", "time_profile"]], optional=["h"]),
     "cavity_radiation" => variant("emissivity"; optional=["cavity", "ambient", "time_profile"])] :
    ["temperature" => variant("temperature"), "heat_flux" => variant("flux"), "convection" => variant("h", "ambient"),
     "radiation" => variant("emissivity", "ambient"; optional=["h"]),
     "cavity_radiation" => variant("emissivity"; optional=["cavity", "ambient"])]

# 필요한 값이 부품의 표에도 전체의 표에도 없으면 `check_heat_bodies!`가 알린다.
function heat_material_key(; transient::Bool, shared::Bool)
    needed = transient ? "비정상에서는 꼭 있어야 한다" : "정상에서는 쓰지 않는다"
    return table("material", [number("conductivity", "W/(m K)", "열전도율. 꼭 있어야 한다"; positive=true),
                              number("density", "kg/m³", "밀도. $(needed)"; positive=true),
                              number("specific_heat", "J/(kg K)", "비열. $(needed)"; positive=true),
                              key("name", :string, "재질의 이름. 풀이에는 쓰지 않는다")],
                 shared ? "재료" : "이 부품의 재료. 적지 않은 값은 전체의 [material]을 쓴다")
end

heat_source_key(; transient::Bool) =
    table("source", [number("volumetric", "W/m³", "몸 안에서 나는 열"; default=0.0);
                     transient ? [time_profile_key("volumetric에 곱하는 시간의 함수")] : KeySpec[]], "열원")

heat_mesh_key(text="격자. 비워 두면 툴이 정한다") =
    table("mesh", [
        key("root_cells", :integer, "가장 긴 변을 나누는 가장 큰 칸의 수"; auto=true, default="auto", positive=true),
        key("interior_level", :integer, "안쪽 칸을 나누는 횟수"; auto=true, default="auto"),
        key("surface_level", :integer, "표면 칸을 나누는 횟수"; auto=true, default="auto"),
        key("max_level", :integer, "나누는 횟수의 한도"; auto=true, default="auto"),
        key("goal_refinement", :bool, "관심 값에 영향이 큰 칸을 나눠 다시 푼다"; auto=true, default="auto"),
        number("goal_tolerance", "", "관심 값의 오차 비율"; default=0.01, positive=true),
    ], text)

heat_part_keys(; transient::Bool) = [
    tables("part", [
        key("name", :string, "부품 이름. geometry를 적으면 꼭 적는다"),
        key("solid", :name_or_number, "[geometry]의 STEP에 든 솔리드의 이름이나 번호"),
        geometry_key(; required=false, text="이 부품의 형상"),
        heat_material_key(; transient, shared=false),
        heat_source_key(; transient),
        heat_mesh_key("이 부품의 격자"),
    ], "재료가 다른 부품. STEP 하나에 솔리드가 여럿이면 생략할 수 있다. 맞닿은 면으로 열이 넘어간다. [goal], [defeaturing], [protect]와 함께 쓰지 않는다";
        exactly_one=[["geometry", "solid"]], needs=["geometry" => ["name"]]),
    tables("contact", [
        key("parts", :strings, "맞닿은 두 부품의 이름"; required=true, count=2),
        number("conductance", "W/(m² K)", "맞닿은 면의 열전달 계수. 0이면 열이 넘어가지 않는다. 적지 않으면 빈틈없이 붙은 것으로 본다"),
    ], "맞닿은 면의 열저항. 적지 않은 쌍은 빈틈없이 붙은 것으로 본다"),
]

function heat_case_keys(; transient::Bool)
    keys = [
        geometry_key(; required=false, text="형상. 부품을 [[part]]로 모두 적으면 생략한다. STEP에 솔리드가 여럿이면 솔리드마다 부품이 된다"),
        heat_material_key(; transient, shared=true),
        heat_source_key(; transient),
        tables("boundary", heat_boundary_keys(; transient), "표면의 열 조건. 적지 않은 표면은 단열이다. 한 자리에 조건이 겹치면 앞의 것을 쓴다";
               selector="kind", variants=heat_variants(; transient)),
        heat_mesh_key(),
        table("goal", [key("name", :string, "이름"), region_key("평균 온도를 재는 구역"; required=true)], "관심 값 (구역의 평균 온도)"),
        tables("probe", [probe_keys(); key("part", :string, "부품 이름. 두 부품이 만나는 자리에서 고를 때 적는다")], "온도를 재는 점"),
        defeaturing_key(), protect_key(), heat_part_keys(; transient)...,
    ]
    push!(keys, table("criteria", [number("max_temperature", "K", "부품의 어느 곳도 넘으면 안 되는 온도"; positive=true)], "결과를 판정하는 기준. 풀이에는 쓰지 않는다"))
    if transient
        push!(keys, table("time", [
            number("end_time", "s", "끝 시각"; required=true, positive=true),
            number("time_step", "s", "시간 간격. 자동이면 온도가 1%보다 적게 바뀔 때까지 줄인다"; auto=true, default="auto", positive=true),
            key("save_every", :integer, "몇 단계마다 남길지. time_step을 직접 정했을 때만 적는다. 적지 않으면 50개까지 남긴다"; positive=true),
            number("initial_temperature", "K", "처음 온도"; default=0.0),
        ], "시간"; required=true))
    end
    return keys
end

function register_heat_schemas!()
    register_case_schemas!("heat3d_steady", [CaseSchema("heat3d_steady", "", "고체의 정상 열전도: 시간이 지나 더 변하지 않는 온도",
                                                        heat_case_keys(; transient=false), "examples/heat3d/plate_hole_step.toml")])
    register_case_schemas!("heat3d_transient", [CaseSchema("heat3d_transient", "", "고체의 비정상 열전도: 시간에 따라 변하는 온도",
                                                           heat_case_keys(; transient=true), "examples/heat3d/plate_hole_transient.toml")])
end

"""
    check_heat_bodies!(errors, solver, params)

열전도 케이스의 몸마다 형상과 재료가 있는지, 조건마다 부품의 이름이 있는지 본다. 부품이 여럿이면 재료를 전체의 `[material]`에도, 부품의 표에도 적을 수 있어서 키 표만으로는 가리지 못한다.
"""
function check_heat_bodies!(errors, solver::AbstractString, params::AbstractDict)
    if solver ∉ ("heat3d_steady", "heat3d_transient")
        return nothing
    end
    needed = solver == "heat3d_transient" ? ("conductivity", "density", "specific_heat") : ("conductivity",)
    shared = get(params, "material", Dict{String, Any}())
    parts = get(params, "part", Any[])
    has_shape = haskey(params, "geometry")
    if !has_shape && (isempty(parts) || any(part -> haskey(part, "solid"), parts))
        push!(errors, CaseIssue("missing_key", "geometry이(가) 없습니다: 형상", ["geometry"]; hint="[geometry]나 자기 형상이 있는 둘 이상의 [[part]]를 적으십시오."))
    end
    if isempty(parts)
        check_heat_material!(errors, needed, shared, ["material"])
    end
    # STEP의 입체는 이름을 적지 않아도 된다. 그 이름이 맞는지는 풀 때 본다.
    names = [get(part, "name", "") for part in parts]
    for (number, boundary) in enumerate(get(params, "boundary", Any[]))
        name = get(boundary, "part", nothing)
        is_missing = has_shape ? name === nothing && !haskey(boundary, "faces") : name ∉ names
        if !isempty(parts) && is_missing
            push!(errors, CaseIssue("missing_key", "부품이 여럿이면 조건마다 part가 필요합니다", ["boundary", number, "part"]; hint=has_shape ? "STEP 조립품이면 faces만 적어도 됩니다." : "부품: $(join(names, ", "))"))
        end
    end
    for (number, part) in enumerate(parts)
        check_heat_material!(errors, needed, merge(shared, get(part, "material", Dict{String, Any}())), ["part", number, "material"])
    end
    return nothing
end

function check_heat_material!(errors, needed, material::AbstractDict, path)
    for name in needed
        if !haskey(material, name)
            push!(errors, CaseIssue("missing_key", "재료에 $(name)이(가) 없습니다", [path; name]))
        end
    end
end
