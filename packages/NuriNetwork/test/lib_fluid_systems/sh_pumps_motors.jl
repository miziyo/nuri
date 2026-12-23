# 작업 505i: Hydraulics (SH) Pumps and Motors 10종을 Simscape 탐침 기록 (식)과 동적 시험 모델 9개 (회로)에 맞춘다.
# 기록과 회로는 benchmarks/matlab/simscape_lib_fluid_systems_sh_pumps_motors(_probe).m에 있다.
using NuriODE: BDF

function sh_pumps_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_sh_pumps_motors_$name.csv")
    header, rows... = readlines(path)
    names = split(header, ',')
    values = Matrix{Float64}(undef, length(rows), length(names))
    for (i, row) in enumerate(rows)
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return Dict(String(name) => values[:, k] for (k, name) in enumerate(names))
end

# 기록 최댓값으로 나눈 최대 차이.
sh_pumps_relative(computed, recorded) = maximum(abs, computed .- recorded) / maximum(abs, recorded)

const SH_PUMPS_FLUIDS = (("", HydraulicFluid(; density_kg_m3=850, kinematic_viscosity_m2_s=18e-6)),
    ("_fluid2", HydraulicFluid(; density_kg_m3=700, kinematic_viscosity_m2_s=40e-6)))
const SH_PUMPS_CM3 = NuriNetwork.SH_CM3_PER_REV
const SH_PUMPS_OTHER = (nominal_speed_rad_s=150, nominal_pressure_Pa=6e6, nominal_viscosity_m2_s=30e-6,
    nominal_density_kg_m3=870, volumetric_efficiency=0.8)
const SH_PUMPS_FRICTION = (no_load_torque_N_m=0.3, torque_pressure_coefficient=2e-6)

# 꺾은선 신호 (times, values)를 램프의 합으로 만든다. 이름 name의 Sum 블록을 돌려준다.
function sh_pumps_piecewise!(system, name, times, values)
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

function sh_pumps_add_inputs!(system, block, inputs)
    for (k, (times, values)) in enumerate(inputs)
        connect!(system, (sh_pumps_piecewise!(system, "$(block)_in$k", times, values), 1), (block, k))
    end
    return system
end

# 펌프 회로: 각속도 원천 → 펌프 (T 접지) → 체적실과 선형 저항. 출력: p_P.
function sh_pumps_pump_case(machine, inputs, volume_m3, resistance)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "load")
    add_component!(net, "source", ControlledAngularVelocitySource(), "shaft", "ground")
    add_component!(net, "machine", machine, "load", "ground", "shaft")
    add_component!(net, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=volume_m3), "load")
    add_component!(net, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=resistance), "load", "ground")
    add_component!(net, "sensor", HydraulicPressureSensor(), "load", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    return sh_pumps_add_inputs!(system, "net", inputs)
end

# 모터 회로: 압력 원천 → 모터 (B 접지) → 관성 0.02와 감쇠 0.1. 출력: ω.
function sh_pumps_motor_case(machine, inputs)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "pa")
    add_component!(net, "source", HydraulicPressureSource(), "ground", "pa")
    add_component!(net, "machine", machine, "pa", "ground", "shaft")
    add_component!(net, "inertia", Inertia(; inertia_kg_m2=0.02), "shaft")
    add_component!(net, "damper", RotationalDamper(; damping_N_m_s_rad=0.1), "shaft", "ground")
    add_component!(net, "sensor", RotationalMotionSensor(), "shaft", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    return sh_pumps_add_inputs!(system, "net", inputs)
end

function sh_pumps_jet_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "load")
    add_component!(net, "drive", HydraulicPressureSource(), "ground", "pa")
    add_component!(net, "suction", HydraulicPressureSource(; source_type=:constant, pressure_Pa=1e5), "ground", "ps")
    add_component!(net, "pump", HydraulicJetPump(), "pa", "ps", "load")
    add_component!(net, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-3), "load")
    add_component!(net, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=3e7), "load", "ground")
    add_component!(net, "sensor", HydraulicPressureSensor(), "load", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    return sh_pumps_add_inputs!(system, "net", (([0, 0.3, 0.6, 0.8, 1], [1e6, 3e6, 3e6, 2e6, 2e6]),))
end

# 사판: 구동기에 질량 1 kg, 용수철 2e4 N/m, 힘 원천. 피스톤에 용수철 1e4 N/m, 감쇠 100 N·s/m. 축 20 rad/s.
# 출력: v_A, x, v_P, 피스톤 위치.
function sh_pumps_swash_case()
    net = PhysicalNetwork()
    add_component!(net, "mass", Mass(; mass_kg=1), "f")
    add_component!(net, "spring", TranslationalSpring(; stiffness_N_m=2e4), "f", "ground")
    add_component!(net, "piston_spring", TranslationalSpring(; stiffness_N_m=1e4), "piston", "ground")
    add_component!(net, "piston_damper", TranslationalDamper(; damping_N_s_m=100), "piston", "ground")
    add_component!(net, "force", ControlledForceSource(), "f", "ground")
    add_component!(net, "speed", ControlledAngularVelocitySource(), "shaft", "ground")
    add_component!(net, "plate", HydraulicSwashPlate(; offset_m=0.02), "f", "piston", "shaft")
    add_component!(net, "actuator_sensor", TranslationalMotionSensor(), "f", "ground")
    add_component!(net, "piston_sensor", TranslationalMotionSensor(), "piston", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    sh_pumps_add_inputs!(system, "net", (([0, 0.1, 0.5, 0.6, 1], [0, 300, 300, -200, -200]), ([0, 1], [20, 20])))
    return system
end

# 포트판과 각 센서: 각 센서 회로망의 출력이 포트판 회로망의 각도 입력이다. p_A = 1e6 Pa, 체적실 1e-5, 저항 5e9.
function sh_pumps_porting_case()
    sensor_net = PhysicalNetwork()
    add_component!(sensor_net, "speed", ControlledAngularVelocitySource(), "shaft", "ground")
    add_component!(sensor_net, "sensor", HydraulicAngleSensor(), "shaft")
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "load")
    add_component!(net, "supply", HydraulicPressureSource(; source_type=:constant, pressure_Pa=1e6), "ground", "pa")
    add_component!(net, "orifice", HydraulicPortingPlateOrifice(), "pa", "load")
    add_component!(net, "chamber", ConstantVolumeHydraulicChamber(; volume_m3=1e-5), "load")
    add_component!(net, "resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=5e9), "load", "ground")
    add_component!(net, "sensor", HydraulicPressureSensor(), "load", "ground")
    system = BlockSystem()
    add_block!(system, "angle", NetworkBlock(sensor_net))
    add_block!(system, "net", NetworkBlock(net))
    sh_pumps_add_inputs!(system, "angle", (([0, 0.2, 1], [0, 30, 30]),))
    connect!(system, ("angle", 1), ("net", 1))
    return system
end

@testset "505i. Hydraulics (SH) Pumps and Motors" begin
    @testset "1. 매개변수" begin
        @test_throws ArgumentError HydraulicFixedDisplacementPump(; loss_model=:input_loss)
        @test_throws ArgumentError HydraulicVariableDisplacementPump(; displacement_threshold_m3_rad=1)
        @test_throws ArgumentError HydraulicPressureCompensatedPump(; total_efficiency=0.9, volumetric_efficiency=0.8)
        @test_throws ArgumentError HydraulicCentrifugalPump(; model=:head)
        @test_throws ArgumentError HydraulicJetPump(; nozzle_area_m2=5e-4)
        @test_throws ArgumentError HydraulicPortingPlateOrifice(; slot_angle_rad=0.1)
        @test NuriNetwork.component_inputs(HydraulicVariableDisplacementMotor()) == 1
        @test NuriNetwork.component_internals(HydraulicJetPump()) == 1
        @test NuriNetwork.component_outputs(HydraulicAngleSensor()) == 1
    end

    @testset "2. 용량 기계 정적 탐침 (유체 2개, 변형 18개)" begin
        machines = ((HydraulicFixedDisplacementPump, (displacement_m3_rad=17SH_PUMPS_CM3,)),
            (HydraulicFixedDisplacementMotor, (displacement_m3_rad=17SH_PUMPS_CM3,)),
            (HydraulicVariableDisplacementPump, (maximum_stroke_m=0.004, maximum_displacement_m3_rad=17SH_PUMPS_CM3)),
            (HydraulicVariableDisplacementMotor, (maximum_stroke_m=0.004, maximum_displacement_m3_rad=17SH_PUMPS_CM3)))
        compensated = ((;), (; SH_PUMPS_OTHER..., maximum_displacement_m3_rad=3e-6, setting_pressure_Pa=5e6,
            regulation_range_Pa=2e6, total_efficiency=0.6))
        worst = 0.0
        for (suffix, fluid) in SH_PUMPS_FLUIDS
            record = sh_pumps_record("probe_machines" * suffix)
            n = 0
            for (machine_type, size) in machines
                variants = ((loss_model=:analytical,), (loss_model=:tabulated_efficiency,), (loss_model=:tabulated_loss,),
                    (; SH_PUMPS_OTHER..., SH_PUMPS_FRICTION..., size...))
                for keywords in variants
                    n += 1
                    machine = NuriNetwork.with_domain_parameters(machine_type(; keywords...), (fluid,))
                    results = [sh_displacement_machine_flows(machine, record["p1_Pa"][i], record["p2_Pa"][i],
                        record["w_rad_s"][i], record["stroke_m"][i]) for i in eachindex(record["p1_Pa"])]
                    worst = max(worst, sh_pumps_relative(first.(results), record["q$(n)_m3_s"]),
                        sh_pumps_relative(last.(results), record["torque$(n)_N_m"]))
                end
            end
            for keywords in compensated
                n += 1
                pump = NuriNetwork.with_domain_parameters(HydraulicPressureCompensatedPump(; keywords...), (fluid,))
                results = [pressure_compensated_pump_flows(pump, record["p1_Pa"][i], record["p2_Pa"][i],
                    record["w_rad_s"][i]) for i in eachindex(record["p1_Pa"])]
                worst = max(worst, sh_pumps_relative([result[1] for result in results], record["q$(n)_m3_s"]),
                    sh_pumps_relative([result[2] for result in results], record["torque$(n)_N_m"]))
            end
        end
        println("SH_PUMPS machines relative=$worst")
        @test worst <= 1e-12
    end

    @testset "3. 가변 용량 D(C)" begin
        record = sh_pumps_record("probe_displacement")
        table = (displacement_model=:table,)
        variants = ((;), (displacement_threshold_m3_rad=2SH_PUMPS_CM3,), table, (; table..., interpolation=:smooth),
            (; table..., extrapolation=:nearest), (; table..., interpolation=:smooth, extrapolation=:nearest),
            (; table..., displacement_threshold_m3_rad=2SH_PUMPS_CM3,
                displacement_table_m3_rad=[-20.0, -5, 3, 19, 25] .* SH_PUMPS_CM3, maximum_displacement_m3_rad=40SH_PUMPS_CM3),
            (; table..., maximum_displacement_m3_rad=40SH_PUMPS_CM3))
        worst = 0.0
        for (n, keywords) in enumerate(variants)
            pump = HydraulicVariableDisplacementPump(; keywords...)
            computed = [NuriNetwork.sh_displacement(pump.law, stroke)[1] for stroke in record["stroke_m"]]
            worst = max(worst, sh_pumps_relative(computed, record["displacement$(n)_m3_rad"]))
        end
        println("SH_PUMPS displacement relative=$worst")
        @test worst <= 1e-12
    end

    @testset "4. 원심 펌프 정적 탐침 (다항식, 1-D 표, 2-D 표)" begin
        other = (correction_factor=0.6, reference_density_kg_m3=700, design_flow_m3_s=90 * NuriNetwork.SH_LITER_PER_MINUTE,
            reference_speed_rad_s=1500 * NuriNetwork.SH_RPM, c1=200, c2=5e4, c3=2e7, c4=4e5, leakage_resistance_Pa_s_m3=5e7,
            constant_torque_N_m=0.4, torque_pressure_coefficient=3e-6)
        one_d = (model=:table_1d,)
        two_d = (model=:table_2d,)
        groups = (("centrifugal", ((;), other, (speed_threshold_rad_s=5,), one_d, (; one_d..., interpolation=:smooth),
                (; one_d..., extrapolation=:nearest), (; one_d..., interpolation=:smooth, extrapolation=:nearest),
                (; one_d..., speed_threshold_rad_s=5))),
            ("centrifugal_2d", (two_d, (; two_d..., interpolation=:smooth), (; two_d..., extrapolation=:nearest),
                (; two_d..., interpolation=:smooth, extrapolation=:nearest))))
        worst = 0.0
        for (suffix, fluid) in SH_PUMPS_FLUIDS
            for (name, variants) in groups
                record = sh_pumps_record("probe_" * name * suffix)
                for (n, keywords) in enumerate(variants)
                    pump = NuriNetwork.with_domain_parameters(HydraulicCentrifugalPump(; keywords...), (fluid,))
                    results = [centrifugal_pump_curve(pump, flow, speed)
                        for (flow, speed) in zip(record["q_m3_s"], record["w_rad_s"])]
                    worst = max(worst, sh_pumps_relative(first.(results), record["dp$(n)_Pa"]),
                        sh_pumps_relative(last.(results), record["torque$(n)_N_m"]))
                end
            end
        end
        println("SH_PUMPS centrifugal relative=$worst")
        @test worst <= 1e-11
    end

    @testset "5. 제트 펌프, 포트판, 사판, 각 센서 정적 탐침" begin
        record = sh_pumps_record("probe_jet_pump")
        fluid = SH_PUMPS_FLUIDS[1][2]
        jets = ((;), (nozzle_area_m2=2e-4, throat_area_m2=5e-4, diffuser_coefficient=0.4, nozzle_loss=0.1, entry_loss=0.03,
            throat_loss=0.2, diffuser_loss=0.15))
        worst_flow = 0.0
        worst_pressure = 0.0
        for i in eachindex(record["variant"])
            pump = NuriNetwork.with_domain_parameters(HydraulicJetPump(; jets[Int(record["variant"][i])]...), (fluid,))
            drive, suction, equation = jet_pump_flows(pump, record["p_A_Pa"][i], record["p_S_Pa"][i], record["p_P_Pa"][i],
                record["p_N_Pa"][i])
            worst_flow = max(worst_flow, abs(drive - record["q_1_m3_s"][i]), abs(suction - record["q_2_m3_s"][i]))
            worst_pressure = max(worst_pressure, abs(equation))
        end
        println("SH_PUMPS jet flow=$worst_flow pressure=$worst_pressure")
        @test worst_flow <= 1e-15
        @test worst_pressure <= 1e-7

        record = sh_pumps_record("probe_porting_plate")
        variants = ((;), (piston_pitch_radius_m=0.04, orifice_diameter_m=0.006, pressure_angle_rad=0.13,
                phase_angle_rad=0.3, slot_angle_rad=0.04, slot_area_m2=5e-6, discharge_coefficient=0.7, critical_reynolds=50,
                leakage_area_m2=1e-7),
            (slot_angle_rad=0.001,), (pressure_angle_rad=0.09, slot_angle_rad=0.03),
            (pressure_angle_rad=0.14, slot_angle_rad=0.08), (phase_angle_rad=-1,))
        worst = 0.0
        for (n, keywords) in enumerate(variants)
            orifice = NuriNetwork.with_domain_parameters(HydraulicPortingPlateOrifice(; keywords...), (fluid,))
            flows = [porting_plate_flow(orifice, angle, drop) for (angle, drop) in zip(record["angle_rad"], record["dp_Pa"])]
            worst = max(worst, sh_pumps_relative(flows, record["q$(n)_m3_s"]))
        end
        println("SH_PUMPS porting relative=$worst")
        @test worst <= 1e-12

        record = sh_pumps_record("probe_swash_plate_angle_sensor")
        plates = ((;), (actuator_arm_m=0.08, pitch_radius_m=0.03, offset_m=0.02, viscous_friction_N_s_m=20))
        worst = 0.0
        for (n, keywords) in enumerate(plates)
            plate = HydraulicSwashPlate(; keywords...)
            piston_velocity = Float64[]
            actuator_force = Float64[]
            torque = Float64[]
            for i in eachindex(record["t_s"])
                speed = record["w$(n)_rad_s"][i]
                a, b, force, shaft_torque, _ = sh_swash_plate_loads(plate, record["rotor_angle$(n)_rad"][i],
                    record["x$(n)_m"][i], speed, record["f_P$(n)_N"][i])
                push!(piston_velocity, a * record["v_A$(n)_m_s"][i] + b * speed)
                push!(actuator_force, force)
                push!(torque, shaft_torque)
            end
            worst = max(worst, sh_pumps_relative(piston_velocity, record["v_P$(n)_m_s"]),
                sh_pumps_relative(actuator_force, record["f_A$(n)_N"]), sh_pumps_relative(torque, record["torque$(n)_N_m"]))
        end
        println("SH_PUMPS swash relative=$worst")
        @test worst <= 1e-12
        for n in 1:2
            @test maximum(abs, mod.(record["sensor_rotor_angle$(n)_rad"], 2π) .- record["sensor_output$(n)_rad"]) <= 1e-12
        end
    end

    @testset "6. 동적 시험 모델 9개 (회로망)" begin
        # (기록 이름, 회로, 비교: (블록, 출력 행, 기록 열, 한계)).
        cases = (
            ("fixed_pump", () -> sh_pumps_pump_case(HydraulicFixedDisplacementPump(),
                (([0, 0.3, 0.6, 0.8, 1], [0, 150, 150, 60, 60]),), 1e-4, 8e9), (("net", 1, "p_P_Pa", 1e-8),)),
            ("variable_pump", () -> sh_pumps_pump_case(HydraulicVariableDisplacementPump(; loss_model=:tabulated_efficiency),
                (([0, 0.2, 1], [0, 100, 100]), ([0, 0.3, 0.6, 0.8, 1], [0.005, 0.005, 0.001, 0.004, 0.004])), 1e-4, 4e9),
                (("net", 1, "p_P_Pa", 1e-8),)),
            ("pressure_compensated_pump", () -> sh_pumps_pump_case(HydraulicPressureCompensatedPump(),
                (([0, 0.3, 0.7, 0.8, 1], [0, 188, 188, 120, 120]),), 1e-4, 1.5e10), (("net", 1, "p_P_Pa", 1e-8),)),
            ("centrifugal_pump", () -> sh_pumps_pump_case(HydraulicCentrifugalPump(),
                (([0, 0.3, 0.6, 0.8, 1], [20, 185, 185, 100, 100]),), 1e-3, 1e8), (("net", 1, "p_P_Pa", 1e-8),)),
            ("fixed_motor", () -> sh_pumps_motor_case(HydraulicFixedDisplacementMotor(; loss_model=:tabulated_loss),
                (([0, 0.2, 0.6, 0.7, 1], [0, 1.5e6, 1.5e6, 5e5, 5e5]),)), (("net", 1, "w_rad_s", 1e-7),)),
            ("variable_motor", () -> sh_pumps_motor_case(HydraulicVariableDisplacementMotor(; displacement_model=:table),
                (([0, 0.2, 1], [0, 3e6, 3e6]), ([0, 0.4, 0.6, 0.8, 1], [0.006, 0.006, 0.0015, 0.003, 0.003]))),
                (("net", 1, "w_rad_s", 1e-7),)),
            ("jet_pump", sh_pumps_jet_case, (("net", 1, "p_P_Pa", 1e-8),)),
            ("swash_plate", sh_pumps_swash_case, (("net", 1, "v_A_m_s", 2e-6), ("net", 2, "x_m", 1e-6),
                ("net", 3, "v_P_m_s", 2e-6))),
            ("porting_plate_angle_sensor", sh_pumps_porting_case, (("angle", 1, "angle_rad", 1e-8),
                ("net", 1, "p_B_Pa", 1e-6))))
        for (name, build, checks) in cases
            record = sh_pumps_record(name)
            result = simulate(build(), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9); t_end=1.0, n_steps=200)
            for (block, row, column, limit) in checks
                error = sh_pumps_relative(result.outputs[block][row, :], record[column])
                println("SH_PUMPS $name $column relative=$error")
                @test error <= limit
            end
        end
    end

    @testset "7. 케이스 파일" begin
        pump = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_variable_displacement_pump",
            "displacement_model" => "table", "loss_model" => "tabulated_loss", "maximum_stroke_m" => 0.004))
        @test pump isa HydraulicVariableDisplacementPump
        @test pump.law.model === :table
        centrifugal = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_centrifugal_pump",
            "model" => "table_2d", "interpolation" => "smooth"))
        @test centrifugal.model === :table_2d
        sensor = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_angle_sensor", "phase_angle_rad" => 1.2))
        @test sensor.phase_angle_rad == 1.2
    end
end
