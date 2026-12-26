# 3D 유동의 케이스 키. 솔버는 하나지만 적은 표에 따라 네 갈래로 풀고, 갈래마다 키가 다르다.
# 외부 유동 (상자 안의 몸), 내부 유동 ([[port]]나 [[wall]]이 있음), 자유 수면 ([free_surface]가 있음), 압축성 유동 ([gas]가 있음), 여러 구역의 열전달 ([[zone]]이 있음).

const FLOW_SIDES = ["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"]

fluid_key(; auto=false, required=true, with_heat=false, with_buoyancy=false) = table("fluid", [
    key("name", :string, "유체의 이름 (fluid_list의 이름). 풀이에는 쓰지 않는다");
    number("viscosity", "m²/s", auto ? "동점성 계수. 자동: 물" : "동점성 계수 (점성 계수 / 밀도)"; required=!auto, auto=auto, positive=true);
    number("density", "kg/m³", auto ? "밀도. 자동: 물" : "밀도"; auto=auto, default=auto ? "auto" : 1.0, positive=true);
    with_heat ? [number("conductivity", "W/(m K)", "열전도율. 적으면 온도도 푼다"; positive=true),
                 number("specific_heat", "J/(kg K)", "비열"; positive=true)] : KeySpec[];
    with_buoyancy ? [number("expansion", "1/K", "부피 팽창률. 적으면 온도 차이가 만드는 부력을 넣는다")] : KeySpec[]
], "유체"; required=required, needs=with_heat ? ["conductivity" => ["specific_heat", "density"], "specific_heat" => ["conductivity"]] : Pair{String, Vector{String}}[])

domain_key() = table("domain", [vector3("lower", "m", "작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "큰 쪽 꼭짓점"; required=true)],
                     "계산할 상자"; required=true)

boundary_side_keys(keys, variants, text) = [key(side, :text_or_table, text; keys=keys, selector="type", variants=variants, default="wall") for side in FLOW_SIDES]

flow_named_points() = [key("name", :string, "이름"; required=true), vector3("point", "m", "재는 점"; required=true)]

report_point_keys() = [
    tables("probes", flow_named_points(), "압력과 속도를 재는 점"),
    tables("pressure_differences", [key("name", :string, "이름"; required=true), vector3("first", "m", "첫 점"; required=true),
                                    vector3("second", "m", "둘째 점"; required=true)], "두 점의 압력 차 (첫 점 − 둘째 점)"),
]

const SCHEME_TEXT = "대류 항의 식. 자동: 칸 Péclet 수로 고른다"
scheme_key() = choice("scheme", ["auto", "quick", "central"], SCHEME_TEXT; default="auto")
internal_scheme_key() = choice("scheme", ["auto", "quick", "central", "bounded_quick"],
                               "$(SCHEME_TEXT). bounded_quick: 칸보다 얇은 느린 층의 옆에서 속도가 지나치게 커지지 않게 한다 (균일 격자)"; default="auto")
cfl_key() = number("cfl", "", "한 단계에 유체가 지나는 칸의 수"; auto=true, positive=true)
end_time_key() = number("end_time", "s", "끝 시각"; auto=true, positive=true)
history_key(text) = key("history", :string, text)

function external_flow_keys()
    boundary_keys = [
        choice("type", ["wall", "slip", "outflow", "inflow", "inflow_parabolic", "periodic"], "조건의 종류"; required=true),
        vector3("velocity", "m/s", "벽이나 유입의 속도"),
        number("temperature", "K", "벽의 온도 또는 들어오는 유체의 온도"),
        number("heat_flux", "W/m²", "벽에서 유체로 들어가는 열유속"),
        number("peak_velocity", "m/s", "포물선 유입의 가장 큰 속도"),
        key("profile_axes", :vector, "포물선 방향의 축 번호 (1, 2, 3)"),
        table("time_profile", [choice("type", ["steady", "sine"], "시간에 따른 모양"; required=true), number("frequency_hz", "Hz", "진동수"; positive=true)],
              "유입 속도의 시간 변화"; selector="type", variants=["steady" => variant(), "sine" => variant("frequency_hz")]),
    ]
    variants = ["wall" => variant(; optional=["velocity", "temperature", "heat_flux"]), "slip" => variant(; optional=["temperature", "heat_flux"]), "outflow" => variant(), "periodic" => variant(),
                "inflow" => variant("velocity"; optional=["time_profile", "temperature"]),
                "inflow_parabolic" => variant("peak_velocity"; optional=["profile_axes", "time_profile", "temperature"])]
    return [
        fluid_key(; with_heat=true, with_buoyancy=true), domain_key(),
        geometry_key(; required=false, text="유체 안에 놓인 몸"),
        geometry_key(; name="fixed_geometry", required=false, text="motion으로 움직이는 몸과 함께 있는 멈춘 몸 (통의 벽, 방해판). 균일 격자에서만 푼다"),
        table("boundary", boundary_side_keys(boundary_keys, variants, "이 면의 조건: \"wall\", \"slip\", \"outflow\", \"periodic\" (마주 보는 두 면에 함께. 균일 격자에서만) 또는 표"), "상자 여섯 면의 조건"),
        table("temperature", [
            number("initial", "K", "처음 온도. 자동: 들어오는 유체의 온도, 없으면 벽 온도의 가운데"; auto=true, default="auto"),
            number("reference", "K", "부력이 0인 온도. 자동: 처음 온도"; auto=true, default="auto"),
            vector3("gravity", "m/s²", "중력. 자동: −z 방향 9.81"; auto=true, default="auto"),
            number("disturbance", "K", "처음 온도에 넣는 작은 흔들림. 자동: 온도 차이의 0.1 %"; auto=true, default="auto"),
        ], "온도의 처음 값과 부력. 온도는 균일 격자에서만 푼다"),
        tables("heat", [key("name", :string, "이름"), choice("side", FLOW_SIDES, "상자의 면"; required=true),
                        vector3("lower", "m", "조각의 작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "조각의 큰 쪽 꼭짓점"; required=true),
                        number("temperature", "K", "조각의 온도"), number("heat_flux", "W/m²", "조각에서 유체로 들어가는 열유속")],
               "상자 면의 일부에만 주는 열 조건"),
        table("viscosity_model", [
            choice("type", ["cross", "carreau", "power_law", "herschel_bulkley"], "점성의 식"; required=true),
            number("zero_shear", "m²/s", "멈춘 유체의 점성. herschel_bulkley에서는 가장 큰 점성"; positive=true),
            number("infinite_shear", "m²/s", "아주 빨리 변형될 때의 점성"; positive=true),
            number("time_constant", "s", "식의 시간 상수"; positive=true),
            number("consistency", "m²/s^(2−n)", "변형 속도 1 /s에서의 점성"; positive=true),
            number("exponent", "", "식의 지수 n"; positive=true),
            number("yield_stress", "m²/s²", "항복 응력 / 밀도"),
            number("minimum", "m²/s", "가장 작은 점성"; positive=true), number("maximum", "m²/s", "가장 큰 점성"; positive=true),
        ], "변형 속도에 따라 변하는 점성. 이때 fluid.viscosity는 자동 설정에만 쓴다 (가장 작은 점성을 적는다). 균일 격자에서만 푼다"; selector="type",
            variants=["cross" => variant("zero_shear", "infinite_shear", "time_constant", "exponent"),
                      "carreau" => variant("zero_shear", "infinite_shear", "time_constant", "exponent"),
                      "power_law" => variant("consistency", "exponent", "minimum", "maximum"),
                      "herschel_bulkley" => variant("zero_shear", "yield_stress", "consistency", "exponent")]),
        table("polymer", [number("viscosity", "m²/s", "고분자가 더하는 점성. 용매의 점성은 fluid.viscosity다"; required=true, positive=true),
                          number("relaxation_time", "s", "응력이 풀리는 시간"; required=true, positive=true)],
              "점탄성 유체 (Oldroyd-B). 몸이나 온도와 함께 풀지 않는다. 균일 격자에서만 푼다"),
        table("driving", [vector3("acceleration", "m/s²", "미는 힘을 밀도로 나눈 값. 되풀이되는 관로의 압력 기울기를 대신한다"; required=true)], "유체 전체를 미는 힘"),
        tables("porous", [key("name", :string, "이름. 결과 이름의 앞에 붙는다"), vector3("lower", "m", "작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "큰 쪽 꼭짓점"; required=true),
                          vector3("darcy", "1/m²", "방향마다의 점성 저항 D: 투과율의 역수. Δp = ρ (ν D U + F U²/2) L"),
                          vector3("forchheimer", "1/m", "방향마다의 관성 저항 F")], "다공질 구역. 균일 격자에서만 푼다"),
        table("motion", [vector3("center", "m", "도는 중심"), vector3("velocity", "m/s", "일정한 속도"), vector3("amplitude", "m", "흔들리는 폭"),
                         number("frequency_hz", "Hz", "흔들리는 진동수"), vector3("angular_velocity", "rad/s", "도는 속도")], "몸의 움직임"),
        table("grid", [
            choice("type", ["uniform", "octree"], "uniform: 같은 칸, octree: 몸 근처만 가는 칸"; default="uniform"),
            number("cell_size", "m", "칸의 크기 (octree에서는 가장 가는 칸)"; auto=true, default="auto", positive=true),
            choice("body_surface", ["auto", "cut", "smooth"], "cut: 몸의 표면으로 칸을 자른다 (2차 정확), smooth: 표면을 두 칸 폭으로 번지게 한다 (1차 정확). 자동: 쓸 수 있으면 cut"; default="auto"),
            number("cells_across_body", "", "octree: 몸의 가장 얇은 변에 둘 칸의 수. cell_size가 자동일 때 쓴다"; auto=true, default="auto", positive=true),
            number("max_hours", "h", "octree: 자동으로 칸을 고를 때 풀이 시간의 한도"; auto=true, default="auto", positive=true),
            key("levels", :integer, "octree: 가장 큰 칸 = cell_size × 2^levels"; auto=true, default="auto"),
            key("band_cells", :integer, "octree: 몸 둘레에 두는 가는 칸의 겹 수"; auto=true, default="auto", positive=true),
            tables("refine_boxes", [vector3("lower", "m", "작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "큰 쪽 꼭짓점"; required=true),
                                    number("cell_size", "m", "이 상자의 칸 크기"; required=true, positive=true)], "octree: 가는 칸을 둘 상자"),
        ], "격자"),
        table("time", [
            choice("mode", ["auto", "steady", "transient"], "steady: 정상 상태까지, transient: end_time까지"; default="auto"),
            cfl_key(), end_time_key(), number("steady_tolerance", "", "정상으로 보는 변화의 크기"; auto=true, positive=true), scheme_key(),
            choice("initial", ["auto", "rest", "inflow"], "처음 상태"; default="auto"),
            number("statistics_start", "s", "평균과 진폭을 재기 시작하는 시각"; default=0.0),
        ], "시간"),
        table("report", [
            number("reference_area", "m²", "힘 계수의 넓이"; positive=true), number("reference_velocity", "m/s", "힘 계수의 속도"; positive=true),
            number("reference_length", "m", "Strouhal 수의 길이"; positive=true),
            choice("force_method", ["control_volume", "surface"], "힘을 재는 방법"; default="control_volume"),
            key("force_box_margin", :integer, "힘을 재는 상자와 몸 사이의 칸 수 (옥트리에서 몸의 표면으로 칸을 자르면 2)"; default=4),
            report_point_keys()...,
        ], "보고할 값"),
        table("output", [vtk_key(), history_key("단계마다 힘을 적을 CSV의 경로. 몸이 없으면 probes의 속도를 적는다")], "결과 파일"),
    ]
end

function internal_flow_keys()
    signal = time_profile_key("포트 값의 시간 변화")
    return [
        fluid_key(; with_heat=true, with_buoyancy=true),
        geometry_key(; text="유체가 채우는 공간. 면을 번호로 고르므로 STEP이나 STL이 필요하다"),
        tables("port", [
            key("name", :string, "이름. 결과 이름의 앞에 붙는다"), faces_key(; required=true),
            choice("type", ["inflow", "pressure", "outflow"], "inflow: 유량을 정함, pressure와 outflow: 압력을 정함"; required=true),
            number("velocity", "m/s", "평균 속도"), number("flow_rate", "m³/s", "유량"),
            choice("profile", ["auto", "developed", "steady_developed", "uniform"], "유입 속도의 분포"; default="auto"),
            number("swirl", "rad/s", "들어오는 유체가 면의 중심을 축으로 도는 각속도. 들어오는 쪽을 오른손 엄지로 가리킬 때 손가락이 감기는 쪽이 양수"),
            number("pressure", "Pa", "압력"; default=0.0),
            number("total_pressure", "Pa", "전압력 p + ρU²/2. 큰 통에서 유체가 들어오는 자리에 pressure 대신 쓴다"), signal, number("temperature", "K", "들어오는 유체의 온도 (온도를 풀 때)"),
        ], "유체가 드나드는 면"; selector="type",
            variants=["inflow" => variant(; optional=["profile", "swirl"], exactly_one=[["velocity", "flow_rate"]]), "pressure" => variant(; optional=["pressure", "total_pressure"]),
                      "outflow" => variant(; optional=["pressure", "total_pressure"])]),
        tables("wall", [faces_key(; required=true), vector3("velocity", "m/s", "미끄러지는 속도"), vector3("angular_velocity", "rad/s", "도는 속도"),
                        vector3("center", "m", "도는 중심")], "움직이는 벽. 적지 않은 면은 멈춘 벽이다"; needs=["angular_velocity" => ["center"]]),
        table("rotating_zone", [vector3("center", "m", "축 위의 가운데 점"; required=true), vector3("angular_velocity", "rad/s", "축 방향의 도는 속도"; required=true),
                                number("radius", "m", "영역의 반지름"; required=true, positive=true), number("length", "m", "축 방향 길이. 적지 않으면 형상의 끝까지"; positive=true)],
              "날개가 도는 원기둥 영역. 안의 벽은 모두 함께 돈다. 날개를 멈춰 두고 회전 좌표로 정상 흐름을 푼다 (MRF). 난류, 균일 격자에서만 쓴다"),
        table("symmetry", [faces_key(; required=true)],
              "흐름이 거울처럼 대칭인 면. 마찰이 없다. 축에 수직이고 형상의 끝에 있어야 한다. 얇은 판의 앞면과 뒷면을 모두 적으면 2D 흐름을 푼다"),
        table("wall_refinement", [
            key("levels", :integer, "칸을 절반으로 나누는 횟수"; default=2, positive=true), faces_key("나눌 벽의 면. 적지 않으면 모든 벽"),
            number("layer_cells", "", "단계마다 벽에서 앞 단계 칸의 몇 배까지 나눌지"; default=4, positive=true),
            tables("boxes", [vector3("lower", "m", "작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "큰 쪽 꼭짓점"; required=true)], "벽과 관계없이 함께 나눌 상자"),
        ], "벽 옆의 칸만 더 가늘게 나눈다. 매끈하게 굽은 벽에서 흐름이 떨어지는 자리처럼 느린 층이 칸보다 얇을 때 쓴다. 균일 격자, k-ε 난류의 정상 흐름에서만 쓴다. 온도, 부력, 복사도 함께 풀 수 있다. 고체와는 함께 쓸 수 없다"),
        table("temperature", [
            number("initial", "K", "처음 온도. 자동: 들어오는 유체의 온도, 없으면 벽 온도의 가운데"; auto=true, default="auto"),
            number("reference", "K", "부력이 0인 온도. 자동: 처음 온도"; auto=true, default="auto"),
            vector3("gravity", "m/s²", "중력. 자동: −z 방향 9.81"; auto=true, default="auto"),
        ], "부력을 넣을 때 ([fluid] expansion)의 처음 온도와 중력"),
        table("radiation", [
            number("absorption", "1/m", "기체의 흡수 계수"; required=true, positive=true), number("emissivity", "", "벽의 방사율 (0보다 크고 1 이하). 자동: 1"; auto=true, default="auto", positive=true),
            key("reradiates", :bool, "단열 벽이 받은 복사를 되돌려 준다. false이면 그 열이 사라진다 (OpenFOAM의 zeroGradient 벽)"; default=true),
        ], "기체와 벽의 복사 (P1 근사). [fluid] expansion이 있어야 한다"),
        tables("heat", [
            key("name", :string, "이름"), faces_key(; required=true),
            key("within", :points, "면에서 이 상자 안의 부분에만 준다 (두 꼭짓점). 같은 면을 within 없이 한 번 더 적으면 나머지 부분의 조건이다"; unit="m", count=2),
            choice("kind", ["temperature", "heat_flux", "convection"], "조건의 종류"; required=true),
            number("temperature", "K", "벽의 온도"), number("flux", "W/m²", "유체로 들어가는 열유속"), number("h", "W/(m² K)", "바깥쪽 열전달 계수"),
            number("ambient", "K", "바깥 온도"),
        ], "벽의 열 조건. 적지 않은 벽은 단열이다"; selector="kind", variants=heat_variants(; transient=false)),
        table("grid", [
            choice("type", ["auto", "uniform", "octree"], "격자의 종류"; default="auto"),
            number("cell_size", "m", "칸의 크기 (octree에서는 가장 가는 칸)"; auto=true, default="auto", positive=true),
            number("cells_across", "", "octree: 좁은 곳의 지름에 두는 칸의 수"; auto=true, positive=true),
            key("buffer_cells", :integer, "octree: 크기가 다른 칸 사이에 두는 겹 수"; auto=true, positive=true),
            key("flow_refinement", :bool, "octree: 속도가 급히 바뀌는 자리를 나눠 다시 푼다"; auto=true, default="auto"),
        ], "격자"),
        table("time", [
            choice("mode", ["auto", "steady", "transient"], "자동: time_profile이 있으면 transient"; default="auto"),
            choice("initial", ["auto", "steady", "rest"], "시각 0의 상태 (transient에서만). steady: 시각 0의 값으로 오래 흐르던 흐름, rest: 멈춘 유체. 자동: 시각 0에 흐르면 steady"; default="auto"),
            cfl_key(), end_time_key(), number("steady_tolerance", "", "정상으로 보는 변화의 크기"; auto=true, positive=true), internal_scheme_key(),
        ], "시간"),
        tables("porous", [key("name", :string, "이름"), vector3("origin", "m", "구역 좌표의 원점"), vector3("direction", "", "구역의 첫째 축"), vector3("side", "", "구역의 둘째 축. 첫째 축에 수직이다"),
                          vector3("lower", "m", "구역 좌표에서 작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "구역 좌표에서 큰 쪽 꼭짓점"; required=true),
                          vector3("darcy", "1/m²", "구역의 축마다의 점성 저항 D. Δp = ρ (ν D U + F U²/2) L"),
                          vector3("forchheimer", "1/m", "구역의 축마다의 관성 저항 F")], "다공질 구역. 균일 격자에서만 푼다"),
        table("turbulence", [
            choice("model", ["auto", "realizable_k_epsilon", "k_epsilon", "k_omega_sst", "none"], "난류 모형. 자동: 균일 격자이고 레이놀즈 수가 2300보다 크면 켠다. 도는 영역이 있으면 표준 k-ε (k_epsilon), 없으면 realizable_k_epsilon"; default="auto"),
            number("intensity", "", "고른 속도로 들어오는 포트의 난류 세기 (0보다 크고 1보다 작다). 자동: 0.16 Re^(-1/8)"; positive=true),
            number("energy", "m²/s²", "고른 속도로 들어오는 포트의 난류 에너지 k. intensity 대신 쓴다"; positive=true),
            number("mixing_length", "m", "고른 속도로 들어오는 포트의 섞임 길이. 자동: 수력 지름의 0.07배"; positive=true),
        ], "난류"),
        table("report", [
            report_point_keys();
            tables("forces", [key("name", :string, "이름"), faces_key(), vector3("center", "m", "토크의 중심"; default=[0.0, 0.0, 0.0]),
                             vector3("box_lower", "m", "상자의 작은 쪽 꼭짓점. 적으면 벽 대신 상자를 지나는 운동량으로 힘만 잰다. 날개처럼 모서리가 가는 몸에 쓴다. 정상 흐름에서만 된다"),
                             vector3("box_upper", "m", "상자의 큰 쪽 꼭짓점")], "벽이 받는 힘과 토크")
        ], "보고할 값"),
        table("criteria", [number("max_pressure_drop", "Pa", "압력 강하가 넘으면 안 되는 값"; positive=true)], "결과를 판정하는 기준. 풀이에는 쓰지 않는다"),
        table("output", [vtk_key(), history_key("단계마다 유량, 압력, 힘을 적을 CSV의 경로 (transient에서만)")], "결과 파일"),
    ]
end

# 흔들리는 수조의 신호 하나: 사인이나 시각마다의 값.
function tank_signal_key(name::AbstractString, text::AbstractString)
    keys = [choice("type", ["sine", "table"], "시간에 따른 모양"; required=true), number("frequency_hz", "Hz", "진동수"; positive=true),
            number("amplitude", "", "흔들리는 폭"), number("mean", "", "평균"),
            key("times", :vector, "시각 목록"; unit="s"), key("values", :vector, "시각마다의 값. 점 사이는 3차 스플라인으로 잇는다")]
    return table(name, keys, text; selector="type", variants=["sine" => variant("frequency_hz", "amplitude", "mean"), "table" => variant("times", "values")])
end

function free_surface_keys()
    boundary_keys = [
        choice("type", ["wall", "slip", "liquid_inflow", "open", "wave", "absorb"], "조건의 종류"; required=true),
        number("velocity", "m/s", "들어오는 속도"), number("flow_rate", "m³/s", "들어오는 유량"),
        number("level", "m", "물의 높이 (좌표)"), key("window", :points, "물이 드나드는 창의 두 꼭짓점"; unit="m", count=2),
        key("follow_surface", :bool, "바닥부터 그때의 수면까지 물이 들어온다. flow_rate와 함께 쓴다"),
        number("height", "m", "파도의 높이 (골에서 마루까지)"; positive=true), number("period", "s", "파도의 주기"; positive=true),
        number("zone_length", "m", "파도를 만들거나 흡수하는 구역의 길이. 자동: 한 파장"; auto=true, default="auto", positive=true),
    ]
    variants = ["wall" => variant(), "slip" => variant(), "open" => variant(; optional=["level"]),
                "liquid_inflow" => variant(; exactly_one=[["velocity", "flow_rate"], ["level", "window", "follow_surface"]]),
                "wave" => variant("height", "period"; optional=["level", "zone_length"]), "absorb" => variant(; optional=["period", "level", "zone_length"])]
    return [
        table("free_surface", [
            number("level", "m", "멈춘 물의 높이 (좌표)"),
            shapes_key(; extra=[vector3("velocity", "m/s", "이 물의 처음 속도"; default=[0.0, 0.0, 0.0])]),
            vector3("gravity", "m/s²", "중력. 자동: [0, 0, -9.81]"; auto=true, default="auto"),
            number("gas_density", "kg/m³", "공기의 밀도"; auto=true, default="auto", positive=true),
            number("gas_viscosity", "m²/s", "공기의 동점성 계수"; auto=true, default="auto", positive=true),
            number("surface_tension", "N/m", "표면 장력 (0이면 끔)"; auto=true, default="auto"),
            number("contact_angle_deg", "도", "물이 \"wall\" 면과 만나는 각. 90보다 작으면 물이 벽을 타고 오른다"; default=90.0, positive=true),
        ], "처음에 물이 있는 자리"; required=true, at_most_one=[["level", "shapes"]]),
        fluid_key(; auto=true, required=false), domain_key(),
        geometry_key(; required=false, text="물속이나 물가에 고정된 몸"),
        table("floating", [
            file_geometry_keys(); shapes_key();
            number("density", "kg/m³", "몸의 밀도"; positive=true); number("mass", "kg", "몸의 질량"; positive=true);
            vector3("center_of_mass", "m", "무게 중심. 적지 않으면 형상에서 구한다");
            key("inertia", :points, "관성 모멘트 3×3 행렬. 적지 않으면 형상에서 구한다"; unit="kg m²", count=3);
            key("free", :strings, "움직일 수 있는 방향"; auto=true, default="auto", choices=["x", "y", "z", "rx", "ry", "rz"]);
            vector3("pivot", "m", "몸이 매인 축의 처음 자리. 적지 않으면 무게 중심 둘레로 돈다")
        ], "물에 떠서 움직이는 몸"; exactly_one=[["density", "mass"]]),
        table("tank_motion", [
            choice("axis", ["x", "y", "z"], "수조가 기우는 축"), vector3("center", "m", "기우는 축 위의 점"; default=[0.0, 0.0, 0.0]),
            key("motion_csv", :string, "운동 표 파일. 첫 줄: time_s와 angle_deg, displacement_x_m, displacement_y_m, displacement_z_m 가운데 쓸 열"),
            tank_signal_key("angle_deg", "기운 각 (도)"), tank_signal_key("displacement_x", "x 방향으로 옮긴 거리 (m)"),
            tank_signal_key("displacement_y", "y 방향으로 옮긴 거리 (m)"), tank_signal_key("displacement_z", "z 방향으로 옮긴 거리 (m)"),
        ], "정해진 대로 흔들리는 닫힌 수조. 물은 수조에 붙은 좌표에서 푼다"),
        table("boundary", boundary_side_keys(boundary_keys, variants, "이 면의 조건: \"wall\", \"slip\", \"open\", \"absorb\" 또는 표"), "상자 여섯 면의 조건"),
        table("grid", [choice("type", ["uniform"], "격자의 종류"; default="uniform"),
                       number("cell_size", "m", "칸의 크기"; auto=true, default="auto", positive=true)], "격자"),
        table("time", [choice("mode", ["auto", "transient"], "항상 시간을 따라 푼다"; default="transient"), end_time_key(), cfl_key()], "시간"; required=true),
        table("report", [choice("front_axis", ["x", "y", "z"], "물 앞끝을 따라갈 축"), tables("gauges", flow_named_points(), "물 높이를 재는 점"),
                         tables("probes", flow_named_points(), "압력을 재는 점")], "보고할 값"),
        table("output", [vtk_key(), number("vtk_interval", "s", "VTK를 쓰는 시간 간격"; positive=true), history_key("단계마다 값을 적을 CSV의 경로")],
              "결과 파일"; needs=["vtk_interval" => ["vtk"]]),
    ]
end

function compressible_keys()
    state_keys() = [number("pressure", "Pa", "압력 (절대 압력)"; required=true, positive=true), number("temperature", "K", "온도"; required=true, positive=true),
                                                      vector3("velocity", "m/s", "속도"; default=[0.0, 0.0, 0.0])]
    boundary_keys = [
        choice("type", ["slip", "inflow", "outflow"], "조건의 종류"; required=true), vector3("velocity", "m/s", "들어오는 기체의 속도"),
        number("temperature", "K", "들어오는 기체의 온도"; positive=true),
        number("pressure", "Pa", "들어오는 기체의 압력, 또는 아음속으로 나가는 면의 압력. 적지 않으면 안쪽의 압력"; positive=true),
    ]
    variants = ["slip" => variant(), "inflow" => variant("velocity", "temperature"; optional=["pressure"]), "outflow" => variant(; optional=["pressure"])]
    return [
        table("gas", [number("gas_constant", "J/(kg K)", "기체 상수 R. 자동: 공기"; auto=true, default="auto", positive=true),
                      number("heat_capacity_ratio", "", "비열비 γ. 자동: 공기"; auto=true, default="auto", positive=true)], "이상 기체. 점성은 없다"; required=true),
        table("initial", [state_keys();
                          tables("regions", [vector3("lower", "m", "작은 쪽 꼭짓점"; required=true); vector3("upper", "m", "큰 쪽 꼭짓점"; required=true); state_keys()],
                                 "처음 상태가 다른 상자. 겹치면 뒤에 적은 것을 쓴다")], "처음 상태"; required=true),
        domain_key(), geometry_key(; required=false, text="기체 안에 고정된 몸"),
        table("boundary", [key(side, :text_or_table, "이 면의 조건: \"slip\", \"outflow\" 또는 표"; keys=boundary_keys, selector="type", variants=variants, default="slip") for side in FLOW_SIDES],
              "상자 여섯 면의 조건"),
        table("grid", [number("cell_size", "m", "칸의 크기. 두께가 칸 하나인 축은 풀지 않는다 (2D 흐름)"; auto=true, default="auto", positive=true)], "격자"),
        table("time", [end_time_key(), cfl_key()], "시간"),
        table("report", [tables("probes", flow_named_points(), "압력, 온도, 밀도, 속도, Mach 수를 재는 점")], "보고할 값"),
        table("output", [vtk_key(), number("vtk_interval", "s", "VTK를 쓰는 시간 간격"; positive=true)], "결과 파일"; needs=["vtk_interval" => ["vtk"]]),
    ]
end

function zone_keys()
    conditions = ["inflow" => variant("speed", "temperature"; optional=["name"]), "outflow" => variant(; optional=["name", "temperature"]),
                  "temperature" => variant("temperature"; optional=["name"]), "heat_flux" => variant("heat_flux"; optional=["name"]), "slip" => variant(; optional=["name"])]
    return [
        domain_key(),
        tables("zone", [
            key("name", :string, "이름"; required=true),
            tables("boxes", [vector3("lower", "m", "작은 쪽 꼭짓점"; required=true), vector3("upper", "m", "큰 쪽 꼭짓점"; required=true)],
                   "구역을 이루는 상자. 겹치면 뒤에 적은 구역을 쓴다"; required=true),
            number("density", "kg/m³", "일정한 밀도"; positive=true), number("molar_mass", "kg/mol", "이상 기체의 몰 질량. 적으면 밀도가 온도에 따라 변한다"; positive=true),
            number("pressure", "Pa", "이상 기체의 절대 압력"; default=101325.0, positive=true), number("viscosity", "Pa s", "점성 계수 μ. 적지 않으면 고체다"; positive=true),
            number("conductivity", "W/(m K)", "열전도율"; required=true, positive=true), number("specific_heat", "J/(kg K)", "비열 (기체는 정압 비열)"; required=true, positive=true),
            number("temperature", "K", "처음 온도. 적지 않으면 [temperature] initial"; positive=true), vector3("velocity", "m/s", "유체의 처음 속도"; default=[0.0, 0.0, 0.0]),
        ], "물성이 하나인 구역"; required=true, exactly_one=[["density", "molar_mass"]]),
        tables("condition", [
            key("name", :string, "이름"), key("zone", :string, "구역의 이름"; required=true), choice("side", FLOW_SIDES, "상자의 면"; required=true),
            choice("type", first.(conditions), "조건의 종류"; required=true), number("speed", "m/s", "들어오는 속도 (안쪽으로)"; positive=true),
            number("temperature", "K", "벽의 온도, 들어오는 유체의 온도"; positive=true), number("heat_flux", "W/m²", "들어가는 열유속"),
        ], "상자 면에서 구역이 닿은 부분의 조건. 적지 않은 면은 단열인 점착 벽이다"; selector="type", variants=conditions),
        tables("contact", [key("zones", :strings, "맞닿은 두 구역의 이름"; required=true), number("resistance", "m² K/W", "접촉 열저항"),
                           number("thickness", "m", "얇은 층의 두께"; positive=true), number("conductivity", "W/(m K)", "얇은 층의 열전도율"; positive=true)],
               "두 구역 사이의 얇은 층"; needs=["thickness" => ["conductivity"], "conductivity" => ["thickness"]], exactly_one=[["resistance", "thickness"]]),
        table("temperature", [number("initial", "K", "처음 온도"; positive=true), vector3("gravity", "m/s²", "중력"; auto=true, default=[0.0, 0.0, -9.81])], "처음 온도와 중력"),
        table("grid", [number("cell_size", "m", "칸의 크기. 구역의 경계는 칸 면에 놓인다"; auto=true, default="auto", positive=true)], "격자"),
        table("time", [number("end_time", "s", "끝 시각"; required=true, positive=true), cfl_key()], "시간"; required=true),
        table("report", [tables("probes", flow_named_points(), "온도와 속도를 재는 점 (점이 든 칸의 값)")], "보고할 값"),
        table("output", [vtk_key(), number("vtk_interval", "s", "VTK를 쓰는 시간 간격"; positive=true), history_key("구역 평균 온도를 적을 CSV의 경로")],
              "결과 파일"; needs=["vtk_interval" => ["vtk"]]),
    ]
end

function choose_flow_schema(params::AbstractDict)
    if haskey(params, "gas")
        return 4
    elseif haskey(params, "zone")
        return 5
    elseif haskey(params, "free_surface")
        return 3
    elseif NuriFlow3D.is_internal_flow_case(params)
        return 2
    end
    return 1
end

function register_flow_schemas!()
    register_case_schemas!("flow3d", [
        CaseSchema("flow3d", "external", "상자 안의 층류: 몸 둘레의 흐름, 온도와 부력 (자연 대류). 힘, 압력, 열을 잰다", external_flow_keys(), "examples/flow3d/dfg_3d_1z.toml"),
        CaseSchema("flow3d", "internal", "형상 안을 흐르는 층류와 난류 (관, 탱크, 냉각판). [[port]]나 [[wall]]을 적거나, STEP이나 STL만 적고 [domain]과 [boundary]를 적지 않으면 이 갈래다. 온도도 풀 수 있다",
                   internal_flow_keys(), "examples/flow3d/pipe_tee.toml"),
        CaseSchema("flow3d", "free_surface", "물과 공기의 경계가 움직이는 흐름 (파도, 탱크, 떠 있는 몸). [free_surface]를 적으면 이 갈래다",
                   free_surface_keys(), "examples/flow3d/dam_break_obstacle.toml"),
        CaseSchema("flow3d", "compressible", "압축성 기체의 빠른 흐름 (충격파, 팽창파). 점성은 넣지 않는다. [gas]를 적으면 이 갈래다",
                   compressible_keys(), "examples/openfoam_tutorials/forward_step.toml"),
        CaseSchema("flow3d", "zones", "물, 공기, 고체가 맞닿은 상자의 층류와 열전달 (히터, 방열판). 기체의 밀도는 온도에 따라 변한다. [[zone]]을 적으면 이 갈래다",
                   zone_keys(), "examples/openfoam_tutorials/multi_region_heater.toml"),
    ]; choose=choose_flow_schema)
end
