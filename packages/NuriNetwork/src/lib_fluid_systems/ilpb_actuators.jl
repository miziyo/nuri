# 작업 502f (lib_fluid_systems): 위치 기반 (PB) 포트의 Single-Acting Actuator (IL-PB), Double-Acting Actuator (IL-PB).
# Simscape 블록 안 구성 (PC simlog로 확인, 쿠션·마찰 끔): casing Spacer (길이 = 행정), rod Spacer (길이 = 막대 길이),
# 방 (Translational Mechanical Converter (IL-PB)), Hard Stop (PB) 2개 (수축 간격 x, 신장 간격 L_s − x).
# 블록 길이 L = x_F − x_B = x + L_rod, 피스톤 변위 x는 0 ~ L_s다.

"""
    ILPBActuator

위치 기반 작동기를 펼친 부품 묶음이다. `chambers`는 (방, 이을 두 마디 이름, 액체 포트 번호)의 튜플,
`spacers`는 (casing, rod) `TranslationalSpacerPB`와 그 마디, `stops`는 (수축, 신장) Hard Stop과 그 마디다.
마디 이름 "B", "F"는 블록 포트, "piston"은 피스톤, "casing_end"는 B·F의 반대쪽 casing 끝이다.
"""
struct ILPBActuator
    chambers::Vector{Tuple{TranslationalMechanicalConverterILPB, Tuple{String, String}, Int}}
    spacers::Vector{Tuple{TranslationalSpacerPB, Tuple{String, String}}}
    stops::Vector{Tuple{TranslationalHardStopPB, Tuple{String, String}}}
    liquid_ports::Int
    initial_length_m::Union{Nothing, Float64}
end

function ilpb_stop(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m)
    if hard_stop_model ∉ (:smooth, :full_undamped, :full_damped)
        throw(ArgumentError("hard_stop_model must be :smooth, :full_undamped, or :full_damped"))
    end
    return TranslationalHardStopPB(; model=hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m,
        initial_length_m=nothing)
end

function ilpb_chamber(area_m2, dead_volume_m3, environment_spec, environment_pressure_Pa, dynamic_compressibility,
        initial_pressure_Pa, nominal_pressure_Pa)
    return TranslationalMechanicalConverterILPB(; interface_area_m2=area_m2, dead_volume_m3, environment_spec,
        environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
end

# 피스톤이 F 쪽이면 casing은 B ~ casing_end (= B + L_s), rod는 piston ~ F다. 수축 방은 (B, piston), 신장 방은
# (piston, casing_end)이다. 피스톤이 B 쪽이면 casing은 casing_end (= F − L_s) ~ F, rod는 B ~ piston이고
# 수축 방은 (piston, F), 신장 방은 (casing_end, piston)이다. 방의 압력은 두 마디를 벌린다.
function ilpb_layout(piston_side, stroke_m, rod_length_m)
    if piston_side === :F
        spacers = [(TranslationalSpacerPB(; length_m=stroke_m), ("B", "casing_end")),
            (TranslationalSpacerPB(; length_m=rod_length_m), ("piston", "F"))]
        return spacers, ("B", "piston"), ("piston", "casing_end")
    elseif piston_side === :B
        spacers = [(TranslationalSpacerPB(; length_m=stroke_m), ("casing_end", "F")),
            (TranslationalSpacerPB(; length_m=rod_length_m), ("B", "piston"))]
        return spacers, ("piston", "F"), ("casing_end", "piston")
    end
    throw(ArgumentError("piston_side must be :F or :B"))
end

"""
    SingleActingActuatorILPB(; piston_side=:F, orientation=:extension, piston_area_m2=0.01, stroke_m=0.1,
        rod_length_m=0.1, dead_volume_m3=1e-5, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4,
        dynamic_compressibility=true, initial_pressure_Pa=101325, nominal_pressure_Pa=101325, initial_length_m=nothing)

Simscape Single-Acting Actuator (IL-PB)이다. 포트 순서 (Af, B, F). `orientation=:extension`이면 Af의 압력이 L을 늘리고
(방이 수축 쪽 자리), `:retraction`이면 줄인다 (방이 신장 쪽 자리). 시작 길이 L₀를 주면 B–F 시작 길이 연결을 만든다.
Simscape R2026a 단동 블록은 `piston_side=:B`여도 안쪽 배치를 뒤집지 않는다 (PC 확인). 그래서 단동은 값만 검사하고
피스톤이 F 쪽인 배치를 쓴다. casing과 rod에 질량이 없으므로 바깥 응답은 어느 배치든 같다.
"""
function SingleActingActuatorILPB(; piston_side=:F, orientation=:extension, piston_area_m2=0.01, stroke_m=0.1,
        rod_length_m=0.1, dead_volume_m3=1e-5, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4,
        dynamic_compressibility=true, initial_pressure_Pa=101325, nominal_pressure_Pa=101325, initial_length_m=nothing)
    stroke_m = positive_liquid_parameter(stroke_m, :stroke_m)
    rod_length_m = pb_parameter(rod_length_m, :rod_length_m)
    # 값 검사만 하고 배치는 피스톤이 F 쪽인 것을 쓴다 (Simscape 단동과 같다).
    ilpb_layout(piston_side, stroke_m, rod_length_m)
    spacers, contraction, extension = ilpb_layout(:F, stroke_m, rod_length_m)
    if orientation === :extension
        nodes = contraction
    elseif orientation === :retraction
        nodes = extension
    else
        throw(ArgumentError("orientation must be :extension or :retraction"))
    end
    chamber = ilpb_chamber(piston_area_m2, dead_volume_m3, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa, nominal_pressure_Pa)
    stop = ilpb_stop(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m)
    stops = [(stop, contraction), (stop, extension)]
    return ILPBActuator([(chamber, nodes, 1)], spacers, stops, 1, ilpb_initial_length(initial_length_m))
end

"""
    DoubleActingActuatorILPB(; piston_side=:F, piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1,
        rod_length_m=0.1, dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, dynamic_compressibility=true, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        nominal_pressure_A_Pa=101325, nominal_pressure_B_Pa=101325, initial_length_m=nothing)

Simscape Double-Acting Actuator (IL-PB)이다. 포트 순서 (Af, Bf, B, F). Af의 압력은 L을 늘리고 Bf의 압력은 줄인다.
방 Af 길이 x, 방 Bf 길이 L_s − x.
"""
function DoubleActingActuatorILPB(; piston_side=:F, piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1,
        rod_length_m=0.1, dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, dynamic_compressibility=true, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        nominal_pressure_A_Pa=101325, nominal_pressure_B_Pa=101325, initial_length_m=nothing)
    stroke_m = positive_liquid_parameter(stroke_m, :stroke_m)
    rod_length_m = pb_parameter(rod_length_m, :rod_length_m)
    spacers, contraction, extension = ilpb_layout(piston_side, stroke_m, rod_length_m)
    chamber_a = ilpb_chamber(piston_area_A_m2, dead_volume_A_m3, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_A_Pa, nominal_pressure_A_Pa)
    chamber_b = ilpb_chamber(piston_area_B_m2, dead_volume_B_m3, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_B_Pa, nominal_pressure_B_Pa)
    stop = ilpb_stop(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m)
    stops = [(stop, contraction), (stop, extension)]
    return ILPBActuator([(chamber_a, contraction, 1), (chamber_b, extension, 2)], spacers, stops, 2,
        ilpb_initial_length(initial_length_m))
end

function ilpb_initial_length(value)
    if value === nothing
        return nothing
    end
    return pb_parameter(value, :initial_length_m)
end

"""
    add_component!(network::PhysicalNetwork, name, actuator::ILPBActuator, ports...)

포트 (Af, (Bf), B, F)로 작동기를 펼친다. 안쪽 마디는 `name/piston`, `name/casing_end`다. 부품 이름은
`name/A` (`name/B`), `name/casing`, `name/rod`, `name/contraction_stop`, `name/extension_stop`,
(시작 길이를 주면) `name/initial_length`다. 더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, actuator::ILPBActuator,
        ports::AbstractString...)
    expected = actuator.liquid_ports + 2
    if length(ports) != expected
        throw(ArgumentError("IL-PB actuator needs $expected port nodes"))
    end
    nodes = Dict("B" => ports[end - 1], "F" => ports[end], "piston" => "$name/piston",
        "casing_end" => "$name/casing_end")
    indices = Int[]
    labels = ("A", "B")
    for (k, (chamber, (first_node, second_node), liquid_port)) in enumerate(actuator.chambers)
        push!(indices, add_component!(network, "$name/$(labels[k])", chamber, nodes[first_node], nodes[second_node],
            ports[liquid_port]))
    end
    spacer_names = ("casing", "rod")
    for (k, (spacer, (first_node, second_node))) in enumerate(actuator.spacers)
        push!(indices, add_component!(network, "$name/$(spacer_names[k])", spacer, nodes[first_node], nodes[second_node]))
    end
    stop_names = ("contraction_stop", "extension_stop")
    for (k, (stop, (first_node, second_node))) in enumerate(actuator.stops)
        push!(indices, add_component!(network, "$name/$(stop_names[k])", stop, nodes[first_node], nodes[second_node]))
    end
    if actuator.initial_length_m !== nothing
        push!(indices, add_component!(network, "$name/initial_length", InitialLengthPB(; length_m=actuator.initial_length_m),
            nodes["B"], nodes["F"]))
    end
    return indices
end
