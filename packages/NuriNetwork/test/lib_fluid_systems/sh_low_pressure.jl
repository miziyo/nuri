# 작업 505k: Hydraulics (SH) 저압 블록, 관로, Hydraulic Fluid를 Simscape 탐침 기록과 동적 시험 모델 8개 (회로)에 맞춘다.
# 기록과 회로는 benchmarks/matlab/simscape_lib_fluid_systems_sh_low_pressure(_probe).m에 있다.
using NuriODE: BDF

function sh_lp_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_sh_low_pressure_$name.csv")
    header, rows... = readlines(path)
    names = split(header, ',')
    values = Matrix{Float64}(undef, length(rows), length(names))
    for (i, row) in enumerate(rows)
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return Dict(String(name) => values[:, k] for (k, name) in enumerate(names))
end

# 기록 최댓값으로 나눈 최대 차이.
sh_lp_relative(computed, recorded) = maximum(abs, computed .- recorded) / maximum(abs, recorded)

# 꺾은선 신호 (times, values)를 램프의 합으로 만든다. 이름 name의 Sum 블록을 돌려준다.
function sh_lp_piecewise!(system, name, times, values)
    slopes = [(values[k + 1] - values[k]) / (times[k + 1] - times[k]) for k in 1:(length(times) - 1)]
    add_block!(system, name * "_0", Constant(values[1]))
    names = [name * "_0"]
    previous = 0.0
    for k in eachindex(slopes)
        change = slopes[k] - previous
        previous = slopes[k]
        if change == 0
            continue
        end
        push!(names, name * "_$k")
        add_block!(system, names[end], Ramp(; slope=change, start_time_s=times[k]))
    end
    add_block!(system, name, Sum(ones(Int, length(names))))
    for (k, block) in enumerate(names)
        connect!(system, (block, 1), (name, k))
    end
    return name
end

function sh_lp_system(net, inputs)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    for (k, (times, values)) in enumerate(inputs)
        connect!(system, (sh_lp_piecewise!(system, "net_in$k", times, values), 1), ("net", k))
    end
    return system
end

sh_lp_simulate(system; absolute_tolerance=1e-9) = simulate(system, BDF(; relative_tolerance=1e-9,
    absolute_tolerance); t_end=2.0, n_steps=400)

const SH_LP_SUPPLY = ([0, 0.3, 1, 1.3, 2], [0, 2e6, 2e6, -5e4, 5e5])
const SH_LP_LOW_SUPPLY = ([0, 0.3, 1, 1.3, 2], [0, 2e5, 2e5, 0, 1e5])
const SH_LP_HEIGHT_A = ([0, 0.5, 1.5, 2], [0, 3, -2, 0])
const SH_LP_HEIGHT_B = ([0, 1, 2], [0, 2, 1])

# 압력 원천 (입력) → 마디 node. resistance가 있으면 선형 저항을 거친다.
function sh_lp_supply!(net, name, node, resistance=nothing)
    if isnothing(resistance)
        add_component!(net, "$(name)_source", HydraulicPressureSource(), "ground", node)
        return net
    end
    add_component!(net, "$(name)_source", HydraulicPressureSource(), "ground", "$(name)_p")
    add_component!(net, "$(name)_resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=resistance),
        "$(name)_p", node)
    return net
end

sh_lp_resistance!(net, name, from, to, resistance) =
    add_component!(net, name, LinearHydraulicResistance(; resistance_Pa_s_m3=resistance), from, to)

# 관 pipe를 A 쪽 유량 센서, 관, B 쪽 유량 센서로 a와 b 사이에 둔다. 압력 센서 2개를 함께 둔다.
# 출력 순서: q_A (2칸), q_B (2칸), p_A, p_B.
function sh_lp_measured_pipe!(net, pipe, a, b)
    add_component!(net, "flow_A", HydraulicFlowRateSensor(), a, "pipe_A")
    add_component!(net, "pipe", pipe, "pipe_A", "pipe_B")
    add_component!(net, "flow_B", HydraulicFlowRateSensor(), "pipe_B", b)
    add_component!(net, "pressure_A", HydraulicPressureSensor(), a, "ground")
    add_component!(net, "pressure_B", HydraulicPressureSensor(), b, "ground")
    return net
end

# 압력 원천, 저항 1e9, 관, 저항 1e9, 기준 (구간 관과 관로 시험).
function sh_lp_line_case(pipe; heights=false)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_lp_supply!(net, "s", "a", 1e9)
    sh_lp_measured_pipe!(net, pipe, "a", "b")
    sh_lp_resistance!(net, "rb", "b", "ground", 1e9)
    inputs = heights ? (SH_LP_SUPPLY, SH_LP_HEIGHT_A, SH_LP_HEIGHT_B) : (SH_LP_SUPPLY,)
    return sh_lp_system(net, inputs)
end

# 동적 기록과 비교: 열 이름 → 출력 행.
function sh_lp_check(result, record, columns, limit)
    outputs = result.outputs["net"]
    for (column, row) in columns
        error = sh_lp_relative(outputs[row, :], record[column])
        @test error < limit
        if error >= limit / 10
            println("sh_low_pressure $column: $error")
        end
    end
end

const SH_LP_PIPE_COLUMNS = ("q_A_m3_s" => 1, "q_B_m3_s" => 3, "p_A_Pa" => 5, "p_B_Pa" => 6)

@testset "Hydraulics (SH) 저압 블록과 관로" begin
    @testset "매개변수 검사" begin
        @test_throws ArgumentError HydraulicPipeLP(; diameter_m=0)
        @test_throws ArgumentError HydraulicResistivePipeLP(; wall_type=:compliant)
        @test_throws ArgumentError HydraulicPipeline(; cross_section=:noncircular, wall_type=:compliant)
        @test_throws ArgumentError HydraulicSegmentedPipeLP(; segments=0)
        @test_throws ArgumentError HydraulicSegmentedPipeline(; segments=2, initial_pressure_Pa=[1, 2, 3])
        @test_throws ArgumentError HydraulicRotatingPipe(; radius_m=0)
        @test_throws ArgumentError HydraulicTank(; level_spec=:table)
        @test_throws ArgumentError HydraulicTank(; tank_area_m2=0)
        @test_throws ArgumentError HydraulicConstantHeadTank(; pipe_diameter_m=0)
        @test_throws ArgumentError HydraulicPartiallyFilledVerticalPipeLP(; elevation_A_m=0)
        @test_throws ArgumentError HydraulicFluidSH(; density_kg_m3=900, kinematic_viscosity_m2_s=1e-5,
            bulk_modulus_Pa=1e9, viscosity_derating_factor=0)
        pipeline = HydraulicPipeline(; wall_type=:compliant, initial_pressure_Pa=1e5)
        @test initial_states(pipeline) ≈ [1e5, 2e-12 * 1e5]
        segmented = HydraulicSegmentedPipeline(; segments=3, initial_pressure_Pa=[1, 2, 3], initial_flow_rate_m3_s=1e-4)
        @test initial_states(segmented) == [1e-4, 1e-4, 1e-4, 1e-4, 1, 2, 3]
        fluid = HydraulicFluidSH(; density_kg_m3=900, kinematic_viscosity_m2_s=1e-5, bulk_modulus_Pa=1e9,
            viscosity_derating_factor=2)
        @test fluid.fluid.kinematic_viscosity_m2_s ≈ 2e-5
    end

    @testset "공개 물성 표 (505l)" begin
        @test length(sh_fluid_names()) == 24
        # 측정점은 그대로 돌려준다 (Eastman Skydrol 자료, Shell Tellus S2 M 자료, IAPWS-95).
        skydrol = sh_fluid_properties(1; temperature_C=38)
        @test skydrol.kinematic_viscosity_m2_s ≈ 11.10e-6 rtol = 1e-12
        @test sh_fluid_properties(1; temperature_C=25).density_kg_m3 ≈ 1008.0 rtol = 1e-12
        @test skydrol.bulk_modulus_Pa ≈ 231000 * 6894.757293168 * exp(-0.0055 * 0.2) rtol = 1e-12
        @test sh_fluid_properties(15; temperature_C=0).kinematic_viscosity_m2_s ≈ 338e-6 rtol = 1e-12
        @test sh_fluid_properties(15; temperature_C=15).density_kg_m3 ≈ 875.0 rtol = 1e-12
        water = sh_fluid_properties(24; temperature_C=20)
        @test water.density_kg_m3 ≈ 998.20715 rtol = 1e-12
        @test water.kinematic_viscosity_m2_s ≈ 1.0033951e-6 rtol = 1e-12
        @test water.bulk_modulus_Pa ≈ 2.1790627e9 rtol = 1e-12
        # 측정점 사이: Walther 직선이 두 측정점 사이의 값을 준다.
        middle = sh_fluid_properties(14; temperature_C=20).kinematic_viscosity_m2_s
        @test 22e-6 < middle < 180e-6
        # API 팽창 식과 따로 잰 디젤 밀도 (ULSD, 70 °C 801.3 kg/m³)의 차이는 0.2 % 안이다.
        @test sh_fluid_properties(21; temperature_C=70).density_kg_m3 ≈ 801.3 rtol = 2e-3
        # 온도가 오르면 ρ, ν, β가 준다.
        for number in 1:24
            cold = sh_fluid_properties(number; temperature_C=0)
            hot = sh_fluid_properties(number; temperature_C=90)
            @test hot.density_kg_m3 < cold.density_kg_m3
            @test hot.kinematic_viscosity_m2_s < cold.kinematic_viscosity_m2_s
        end
        @test_throws ArgumentError sh_fluid_properties(0)
        @test_throws ArgumentError sh_fluid_properties(25)
        @test_throws ArgumentError sh_fluid_properties(1; temperature_C=-70)
        @test_throws ArgumentError sh_fluid_properties(1; temperature_C=260)
        @test_throws ArgumentError sh_fluid_properties(23; temperature_C=150)
        @test_throws ArgumentError sh_fluid_properties(24; temperature_C=-5)
        block = HydraulicFluidSH(; fluid=24, temperature_C=20, trapped_air_fraction=0)
        @test block.fluid.density_kg_m3 ≈ 998.20715 rtol = 1e-12
        @test block.fluid.bulk_modulus_Pa ≈ 2.1790627e9 rtol = 1e-12
        default = HydraulicFluidSH()
        expected = sh_fluid_properties(1; temperature_C=60)
        @test default.fluid.kinematic_viscosity_m2_s ≈ expected.kinematic_viscosity_m2_s
        override = HydraulicFluidSH(; fluid=3, bulk_modulus_Pa=1.2e9)
        @test override.fluid.bulk_modulus_Pa == 1.2e9
        @test override.fluid.density_kg_m3 ≈ sh_fluid_properties(3).density_kg_m3
    end

    @testset "Simscape 탐침 (식)" begin
        custom = (CustomHydraulicFluid().fluid,)
        noncircular = (; cross_section=:noncircular, area_m2=2e-4, hydraulic_diameter_m=8e-3, shape_factor=50,
            length_m=3, added_length_m=0.5, roughness_m=5e-5, laminar_reynolds=1500, turbulent_reynolds=5000)
        # 저항 관: 기록 유량에서 계산한 압력 차와 기록 압력 차.
        variants = ((; elevation_A_m=3, elevation_B_m=-2), (; noncircular..., elevation_A_m=-1, elevation_B_m=4,
            gravity_m_s2=9.7))
        for (n, parameters) in enumerate(variants)
            record = sh_lp_record("probe_resistive_pipe$n")
            pipe = with_domain_parameters(HydraulicResistivePipeLP(; parameters...), custom)
            drop = record["p_A_Pa"] .- record["p_B_Pa"]
            @test sh_lp_relative(sh_pipe_tube_drop.(Ref(pipe), record["q_m3_s"]), drop) < 1e-12
        end
        record = sh_lp_record("probe_resistive_pipe_variable1")
        pipe = with_domain_parameters(HydraulicResistivePipeLPVariableElevation(), custom)
        head = 850 * 9.80665 .* (record["z_A_m"] .- record["z_B_m"])
        drop = record["p_A_Pa"] .- record["p_B_Pa"]
        @test sh_lp_relative(sh_pipe_tube_drop.(Ref(pipe), record["q_m3_s"]) .- head, drop) < 1e-12

        # 회전 관: 원심 압력과 유량.
        variants = ((;), (; area_m2=3e-5, radius_m=0.05, discharge_coefficient=0.7))
        for (n, parameters) in enumerate(variants)
            record = sh_lp_record("probe_rotating_pipe$n")
            pipe = with_domain_parameters(HydraulicRotatingPipe(; parameters...), custom)
            speed = record["w_rad_s"]
            @test sh_lp_relative(rotating_pipe_pressure.(Ref(pipe), speed), record["p_centrifugal_Pa"]) < 1e-12
            flow = rotating_pipe_flow.(Ref(pipe), record["p_A_Pa"], record["p_B_Pa"], speed)
            @test sh_lp_relative(flow, record["q_m3_s"]) < 1e-12
        end

        # 탱크: 기록 유량과 체적에서 계산한 포트 압력.
        variants = ((;), (; pressure_Pa=1e4, fluid_level_m=2.5, pipe_diameter_m=0.012, loss_coefficient=2.5,
            gravity_m_s2=9.7))
        for (n, parameters) in enumerate(variants)
            record = sh_lp_record("probe_constant_head_tank$n")
            tank = with_domain_parameters(HydraulicConstantHeadTank(; parameters...), custom)
            pressure = tank_port_pressure.(Ref(tank), record["q_m3_s"], record["volume_m3"])
            @test sh_lp_relative(pressure, record["p_T_Pa"]) < 1e-11
        end
        variants = ((;), (; pressure_Pa=1e4, tank_area_m2=50, pipe_diameter_m=0.012, loss_coefficient=2.5,
            gravity_m_s2=9.7, minimum_level_m=0.5))
        for (n, parameters) in enumerate(variants)
            record = sh_lp_record("probe_tank$n")
            tank = with_domain_parameters(HydraulicTank(; parameters...), custom)
            @test sh_lp_relative(tank_level.(Ref(tank), record["volume_m3"]), record["level_m"]) < 1e-12
            pressure = tank_port_pressure.(Ref(tank), record["q_m3_s"], record["volume_m3"])
            @test sh_lp_relative(pressure, record["p_T_Pa"]) < 1e-11
        end

        # 부분 충전 수직관: 빈 관이 아닌 기록의 운동량 식.
        small = (; length_m=6, added_length_m=2, elevation_A_m=5, elevation_B_m=2, diameter_m=0.05)
        other = (; small..., cross_section=:noncircular, area_m2=2e-3, hydraulic_diameter_m=0.03, shape_factor=50,
            laminar_reynolds=1500, turbulent_reynolds=5000, roughness_m=2e-4, minimum_volume_m3=1e-3)
        for (n, parameters) in enumerate((small, other, small, other))
            record = sh_lp_record("probe_vertical_pipe$n")
            pipe = with_domain_parameters(HydraulicPartiallyFilledVerticalPipeLP(; parameters...), custom)
            rows = findall(!iszero, record["q_B_m3_s"])
            level = record["level_m"][rows]
            flow = record["q_B_m3_s"][rows]
            weight = record["p_A_Pa"][rows] .- record["p_B_Pa"][rows] .+ 850 * 9.80665 .* level
            friction = vertical_pipe_friction.(Ref(pipe), flow, level)
            @test sh_lp_relative(friction, weight) < 1e-10
        end
    end

    @testset "동적 시험 모델: $name" for name in ("pipe_lp", "pipe_lp_variable", "resistive_pipes",
            "segmented_pipe_lp", "pipeline", "segmented_pipeline", "rotating_pipe", "vertical_pipe")
        record = sh_lp_record(name)
        if name == "pipe_lp"
            net = PhysicalNetwork()
            add_component!(net, "fluid", CustomHydraulicFluid(), "a")
            sh_lp_measured_pipe!(net, HydraulicPipeLP(; diameter_m=0.02, elevation_A_m=2), "a", "b")
            add_component!(net, "head", HydraulicConstantHeadTank(; fluid_level_m=6), "a")
            add_component!(net, "tank", HydraulicTank(; tank_area_m2=0.01, initial_volume_m3=2e-3), "c")
            sh_lp_resistance!(net, "rb", "b", "c", 1e7)
            sh_lp_supply!(net, "s", "b", 1e8)
            result = sh_lp_simulate(sh_lp_system(net, (SH_LP_LOW_SUPPLY,)))
            sh_lp_check(result, record, (SH_LP_PIPE_COLUMNS..., "head_volume_m3" => 7, "tank_volume_m3" => 8), 1e-7)
            # 빈 탱크: 유량 원천으로 V를 0 아래로 내렸다가 다시 채운다 (h는 h_min에 머문다).
            empty = sh_lp_record("probe_tank_empty1")
            net = PhysicalNetwork()
            add_component!(net, "fluid", CustomHydraulicFluid(), "t")
            add_component!(net, "source", HydraulicFlowRateSource(), "ground", "t")
            add_component!(net, "tank", HydraulicTank(; tank_area_m2=0.1, minimum_level_m=2e-3,
                initial_volume_m3=4e-4), "t")
            add_component!(net, "pressure", HydraulicPressureSensor(), "t", "ground")
            inputs = (([0, 0.5, 1, 1.5, 2], [0, 0, -1e-3, -1e-3, 2e-3]),)
            result = sh_lp_simulate(sh_lp_system(net, inputs); absolute_tolerance=1e-13)
            outputs = result.outputs["net"]
            @test sh_lp_relative(outputs[1, 1:2:end], empty["volume_m3"]) < 1e-7
            @test sh_lp_relative(outputs[2, 1:2:end], empty["p_T_Pa"]) < 1e-7
        elseif name == "pipe_lp_variable"
            pipe = HydraulicPipeLPVariableElevation(; wall_type=:compliant, pressure_diameter_coefficient_m_Pa=2e-10)
            result = sh_lp_simulate(sh_lp_line_case(pipe; heights=true))
            sh_lp_check(result, record, SH_LP_PIPE_COLUMNS, 1e-7)
        elseif name == "resistive_pipes"
            net = PhysicalNetwork()
            add_component!(net, "fluid", CustomHydraulicFluid(), "a")
            sh_lp_supply!(net, "s", "a")
            add_component!(net, "flow_1", HydraulicFlowRateSensor(), "a", "a1")
            add_component!(net, "first", HydraulicResistivePipeLP(; elevation_B_m=3), "a1", "b")
            add_component!(net, "flow_2", HydraulicFlowRateSensor(), "b", "b1")
            add_component!(net, "second", HydraulicResistivePipeLPVariableElevation(; length_m=2), "b1", "ground")
            add_component!(net, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-3), "b")
            add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
            result = sh_lp_simulate(sh_lp_system(net, (SH_LP_SUPPLY, SH_LP_HEIGHT_A, SH_LP_HEIGHT_B)))
            sh_lp_check(result, record, ("q_1_m3_s" => 1, "q_2_m3_s" => 3, "p_B_Pa" => 5), 1e-7)
        elseif name == "segmented_pipe_lp"
            pipe = HydraulicSegmentedPipeLP(; segments=3, elevation_A_m=4)
            result = sh_lp_simulate(sh_lp_line_case(pipe))
            sh_lp_check(result, record, ("q_1_m3_s" => 1, "q_4_m3_s" => 3, "p_A_Pa" => 5, "p_B_Pa" => 6), 1e-7)
        elseif name == "pipeline"
            result = sh_lp_simulate(sh_lp_line_case(HydraulicPipeline()))
            sh_lp_check(result, record, SH_LP_PIPE_COLUMNS, 1e-7)
        elseif name == "segmented_pipeline"
            pipe = HydraulicSegmentedPipeline(; segments=3, wall_type=:compliant, initial_pressure_Pa=[1e5, 2e5, 1e5])
            result = sh_lp_simulate(sh_lp_line_case(pipe))
            sh_lp_check(result, record, ("q_1_m3_s" => 1, "q_4_m3_s" => 3, "p_A_Pa" => 5, "p_B_Pa" => 6), 1e-7)
        elseif name == "rotating_pipe"
            net = PhysicalNetwork()
            add_component!(net, "fluid", CustomHydraulicFluid(), "a")
            sh_lp_supply!(net, "s", "a")
            add_component!(net, "flow", HydraulicFlowRateSensor(), "a", "a1")
            add_component!(net, "pipe", HydraulicRotatingPipe(; area_m2=2e-6), "a1", "b")
            add_component!(net, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-3), "b")
            sh_lp_resistance!(net, "rb", "b", "ground", 1e9)
            add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
            inputs = (([0, 0.5, 1, 2], [0, 5e5, 5e5, 0]), ([0, 0.5, 1, 1.5, 2], [0, 0, 1000, 1000, 0]))
            result = sh_lp_simulate(sh_lp_system(net, inputs))
            sh_lp_check(result, record, ("q_m3_s" => 1, "p_B_Pa" => 3), 1e-7)
            pipe = HydraulicRotatingPipe(; area_m2=2e-6)
            @test rotating_pipe_pressure(pipe, 1000.0) ≈ 961.8732 * (1000 * 0.03)^2 / 2
        else
            net = PhysicalNetwork()
            add_component!(net, "fluid", CustomHydraulicFluid(), "b")
            sh_lp_supply!(net, "s", "b", 1e6)
            pipe = HydraulicPartiallyFilledVerticalPipeLP(; length_m=3, added_length_m=1, elevation_A_m=3,
                diameter_m=0.05)
            add_component!(net, "flow_A", HydraulicFlowRateSensor(), "ground", "top")
            add_component!(net, "pipe", pipe, "top", "bottom")
            add_component!(net, "flow_B", HydraulicFlowRateSensor(), "bottom", "b")
            add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
            inputs = (([0, 0.2, 0.9, 1.2, 2], [2.6e4, 1e4, 1e4, 5e4, 5e4]), ([0, 1.6, 1.7, 2], [0, 0, 1e-2, 1e-2]))
            result = sh_lp_simulate(sh_lp_system(net, inputs))
            outputs = result.outputs["net"]
            # 시작 시각의 q_A는 Simscape가 0으로 적는다 (모드 설명 참고) → 뺀다.
            @test sh_lp_relative(outputs[1, 2:end], record["q_A_m3_s"][2:end]) < 1e-7
            sh_lp_check(result, record, ("level_m" => 3, "q_B_m3_s" => 4, "p_B_Pa" => 6), 1e-7)
        end
    end
end
