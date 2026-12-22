# Driveline Spark Ignition Engine: 크랭크축, SI 실린더, 점화기, 흡기, 배기 열 모델을 묶는 조립 블록.
# 원본은 하위 블록을 이은 조립 블록이다. 실린더는 NuriSystem 블록이고 나머지는 회로망 부품이라
# 회로망 쪽 부품을 넣는 `add_spark_ignition_engine!`과 블록 쪽 연결 `connect_spark_ignition_engine!` 두 단계로 만든다.

"""
    SparkIgnitionEngine(; cylinders=1, bore_m=0.0725, stroke_m=0.0805, rod_length_m=0.141, compression_ratio=11,
                        discharge_coefficient=0.9, ambient_pressure_Pa=101325, ambient_temperature_K=298.15,
                        initial_angle_deg=0, two_cylinder_offset_deg=270, throttle_time_constant_s=0.1,
                        rest_angle_deg=3, plate_diameter_m=0.05, leakage_area_m2=1e-4, manifold_volume_m3=1e-3,
                        initial_manifold_pressure_Pa=ambient_pressure_Pa, exhaust_area_m2=1, exhaust_mass_kg=5,
                        exhaust_specific_heat_J_kg_K=100, exhaust_time_constant_s=10, cylinder_options...)

Simscape Driveline Spark Ignition Engine (기본값은 조립 블록의 기본값). 하위 부품은

    크랭크축 (`Crankshaft`, 포트 F) ← 실린더 일률 CylPwrᵢ
    SI 실린더 i (`SICombustionCylinder`) ← crkposᵢ, ω, Pim, fireᵢ, AFR, InVT, ExVT
    점화기 (`IgnitionTrigger`) ← IgSw, crkposᵢ, SA
    흡기 (`AirIntake`) ← Thr, ω, V_displ = n π (b/2)² s
    배기 열 모델 (`ExhaustManifoldThermal`) ← Weoᵢ

이다. 바깥 입력은 Thr, IgSw, SA [° BTDC], AfrCmd, InVT [°], ExVT [°] 여섯 개다.
원본처럼 실린더의 배압 입력은 쓰지 않는다 (배압은 속도 식). 원본의 흡기 기체 상수 287.058과
실린더 기체 상수 288.1965는 서로 다르며 그대로 둔다.
"""
struct SparkIgnitionEngine
    cylinders::Int
    cylinder_blocks::Vector{SICombustionCylinder}
    crank::Crankshaft
    trigger::IgnitionTrigger
    intake::AirIntake
    exhaust::ExhaustManifoldThermal

    function SparkIgnitionEngine(; cylinders=1, bore_m=0.0725, stroke_m=0.0805, rod_length_m=0.141,
                                 compression_ratio=11, discharge_coefficient=0.9, ambient_pressure_Pa=101325,
                                 ambient_temperature_K=298.15, initial_angle_deg=0, two_cylinder_offset_deg=270,
                                 throttle_time_constant_s=0.1, rest_angle_deg=3, plate_diameter_m=0.05,
                                 leakage_area_m2=1e-4, manifold_volume_m3=1e-3,
                                 initial_manifold_pressure_Pa=ambient_pressure_Pa, exhaust_area_m2=1,
                                 exhaust_mass_kg=5, exhaust_specific_heat_J_kg_K=100, exhaust_time_constant_s=10,
                                 cylinder_options...)
        if cylinders ∉ (1, 2, 3, 4)
            throw(ArgumentError("cylinders must be 1, 2, 3 or 4"))
        end
        blocks = SICombustionCylinder[]
        for k in 1:cylinders
            block = SICombustionCylinder(; bore_m, stroke_m, rod_length_m, compression_ratio, discharge_coefficient,
                ambient_pressure_Pa, ambient_temperature_K, cylinder=k, cylinder_options...)
            push!(blocks, block)
        end
        crank = Crankshaft(; cylinders, initial_angle_deg, two_cylinder_offset_deg)
        trigger = IgnitionTrigger(; cylinders)
        displacement = cylinders * pi * (bore_m / 2)^2 * stroke_m
        intake = AirIntake(; ambient_pressure_Pa, ambient_temperature_K, rest_angle_deg, plate_diameter_m,
            leakage_area_m2, manifold_volume_m3, displacement_m3=displacement, throttle_time_constant_s,
            initial_pressure_Pa=initial_manifold_pressure_Pa)
        exhaust = ExhaustManifoldThermal(; inputs=cylinders, ambient_temperature_K, area_m2=exhaust_area_m2,
            mass_kg=exhaust_mass_kg, specific_heat_J_kg_K=exhaust_specific_heat_J_kg_K,
            gas_time_constant_s=exhaust_time_constant_s)
        return new(cylinders, blocks, crank, trigger, intake, exhaust)
    end
end

"""
    add_spark_ignition_engine!(network, name, engine, node)

회로망에 크랭크축 (마디 `node`가 포트 F), 점화기, 흡기, 배기 열 모델을 `name_crank`, `name_trigger`,
`name_intake`, `name_exhaust`로 넣는다. 회로망을 `NetworkBlock`으로 만들기 전에 부른다.
"""
function add_spark_ignition_engine!(network::PhysicalNetwork, name, engine::SparkIgnitionEngine, node)
    add_component!(network, name * "_crank", engine.crank, node)
    add_component!(network, name * "_trigger", engine.trigger)
    add_component!(network, name * "_intake", engine.intake)
    add_component!(network, name * "_exhaust", engine.exhaust)
    return network
end

"""
    network_signal_offsets(network, component_name)

회로망 블록의 입력·출력 벡터에서 부품 `component_name`의 첫 입력 앞, 첫 출력 앞 자리 수를 반환한다.
입력과 출력은 부품을 넣은 순서로 이어 붙는다.
"""
function network_signal_offsets(network::PhysicalNetwork, component_name)
    input_offset = 0
    output_offset = 0
    for (i, name) in enumerate(network.names)
        if name == component_name
            return input_offset, output_offset
        end
        component = network.components[i]
        input_offset += component_inputs(component)
        output_offset += component_outputs(component)
    end
    throw(ArgumentError("component $component_name is not in the network"))
end

"""
    connect_spark_ignition_engine!(system, name, engine, network, network_block_name)

`add_spark_ignition_engine!` 뒤 회로망 블록이 `network_block_name`으로 시스템에 있을 때 부른다. 실린더 블록
`name_cyl1` …과 바깥 입력을 나누는 이득 1 블록 `name_Thr`, `name_IgSw`, `name_SA`, `name_AfrCmd`,
`name_InVT`, `name_ExVT`를 넣고 잇는다. 바깥 신호는 이 이득 블록의 입력 1에 잇는다.
"""
function connect_spark_ignition_engine!(system, name, engine::SparkIgnitionEngine, network::PhysicalNetwork,
                                        network_block_name)
    n = engine.cylinders
    crank_input, crank_output = network_signal_offsets(network, name * "_crank")
    trigger_input, trigger_output = network_signal_offsets(network, name * "_trigger")
    intake_input, intake_output = network_signal_offsets(network, name * "_intake")
    exhaust_input, _ = network_signal_offsets(network, name * "_exhaust")
    for label in ("Thr", "IgSw", "SA", "AfrCmd", "InVT", "ExVT")
        NuriSystem.add_block!(system, name * "_" * label, NuriSystem.Gain(1.0))
    end
    speed_port = crank_output + n + 1
    # 흡기: (Thr, ω). 점화기: (IgSw, crkpos₁…ₙ, SA).
    NuriSystem.connect!(system, (name * "_Thr", 1), (network_block_name, intake_input + 1))
    NuriSystem.connect!(system, (network_block_name, speed_port), (network_block_name, intake_input + 2))
    NuriSystem.connect!(system, (name * "_IgSw", 1), (network_block_name, trigger_input + 1))
    NuriSystem.connect!(system, (name * "_SA", 1), (network_block_name, trigger_input + n + 2))
    for k in 1:n
        cylinder_name = name * "_cyl$k"
        NuriSystem.add_block!(system, cylinder_name, engine.cylinder_blocks[k])
        crank_angle_port = crank_output + k
        NuriSystem.connect!(system, (network_block_name, crank_angle_port), (network_block_name, trigger_input + 1 + k))
        # 실린더 입력: (fire, AFR, InVT, ExVT, Pim, crkpos, ω).
        NuriSystem.connect!(system, (network_block_name, trigger_output + k), (cylinder_name, 1))
        NuriSystem.connect!(system, (name * "_AfrCmd", 1), (cylinder_name, 2))
        NuriSystem.connect!(system, (name * "_InVT", 1), (cylinder_name, 3))
        NuriSystem.connect!(system, (name * "_ExVT", 1), (cylinder_name, 4))
        NuriSystem.connect!(system, (network_block_name, intake_output + 1), (cylinder_name, 5))
        NuriSystem.connect!(system, (network_block_name, crank_angle_port), (cylinder_name, 6))
        NuriSystem.connect!(system, (network_block_name, speed_port), (cylinder_name, 7))
        # 실린더 출력: CylPwr → 크랭크축, Weo → 배기 열 모델.
        NuriSystem.connect!(system, (cylinder_name, 1), (network_block_name, crank_input + k))
        NuriSystem.connect!(system, (cylinder_name, 2), (network_block_name, exhaust_input + k))
    end
    return system
end
