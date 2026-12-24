# 3D 열전도 (정상, 비정상)의 케이스 키.

heat_boundary_keys(; transient::Bool) = [
    [choice("kind", ["temperature", "heat_flux", "convection", "radiation"], "조건의 종류. radiation은 주위로 나가는 복사열이다"; required=true),
     faces_key(),
     region_key("이 도형 안에 든 표면"),
     number("temperature", "K", "정해진 온도"),
     number("flux", "W/m²", "들어오는 열유속 (몸으로 들어가면 양수)"),
     number("h", "W/(m² K)", "열전달 계수. 복사에 함께 적으면 같은 주위 온도의 대류도 준다"),
     number("emissivity", "", "방사율 ε (0보다 크고 1까지)"; positive=true),
     number("ambient", "K", "주위 온도")];
    transient ? [time_profile_key("시간에 따라 변하는 조건. 온도, 대류, 복사에는 temperature나 ambient 대신 values (K)로, 열유속에는 flux에 곱하는 factors로 적는다";
                                  values_text="시각마다의 온도 (K)")] : KeySpec[]
]

heat_variants(; transient::Bool) = transient ?
    ["temperature" => variant(; exactly_one=[["temperature", "time_profile"]]), "heat_flux" => variant("flux"; optional=["time_profile"]),
     "convection" => variant("h"; exactly_one=[["ambient", "time_profile"]]),
     "radiation" => variant("emissivity"; exactly_one=[["ambient", "time_profile"]], optional=["h"])] :
    ["temperature" => variant("temperature"), "heat_flux" => variant("flux"), "convection" => variant("h", "ambient"),
     "radiation" => variant("emissivity", "ambient"; optional=["h"])]

function heat_case_keys(; transient::Bool)
    material = [number("conductivity", "W/(m K)", "열전도율"; required=true, positive=true),
                number("density", "kg/m³", "밀도"; required=transient, positive=true),
                number("specific_heat", "J/(kg K)", "비열"; required=transient, positive=true),
                key("name", :string, "재질의 이름. 풀이에는 쓰지 않는다")]
    keys = [
        geometry_key(),
        table("material", material, "재료"; required=true),
        table("source", [number("volumetric", "W/m³", "몸 안에서 나는 열"; default=0.0);
                         transient ? [time_profile_key("volumetric에 곱하는 시간의 함수")] : KeySpec[]], "열원"),
        tables("boundary", heat_boundary_keys(; transient), "표면의 열 조건. 적지 않은 표면은 단열이다. 한 자리에 조건이 겹치면 앞의 것을 쓴다";
               selector="kind", variants=heat_variants(; transient)),
        table("mesh", [
            key("root_cells", :integer, "가장 긴 변을 나누는 가장 큰 칸의 수"; auto=true, default="auto", positive=true),
            key("interior_level", :integer, "안쪽 칸을 나누는 횟수"; auto=true, default="auto"),
            key("surface_level", :integer, "표면 칸을 나누는 횟수"; auto=true, default="auto"),
            key("max_level", :integer, "나누는 횟수의 한도"; auto=true, default="auto"),
            key("goal_refinement", :bool, "관심 값에 영향이 큰 칸을 나눠 다시 푼다"; auto=true, default="auto"),
            number("goal_tolerance", "", "관심 값의 오차 비율"; default=0.01, positive=true),
        ], "격자. 비워 두면 툴이 정한다"),
        table("goal", [key("name", :string, "이름"), region_key("평균 온도를 재는 구역"; required=true)], "관심 값 (구역의 평균 온도)"),
        tables("probe", probe_keys(), "온도를 재는 점"),
        defeaturing_key(), protect_key(),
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
