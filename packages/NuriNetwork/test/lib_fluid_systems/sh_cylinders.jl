# 작업 505j: Hydraulics (SH) 실린더 10종, 축압기 2종, 저장조를 Simscape 탐침 기록 (식, 속도 강제 회로)과
# 동적 시험 모델 9개 (회로)에 맞춘다. 기록과 회로는 benchmarks/matlab/simscape_lib_fluid_systems_sh_cylinders(_probe).m에 있다.
using NuriODE: BDF

function sh_cyl_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_sh_cylinders_$name.csv")
    header, rows... = readlines(path)
    names = split(header, ',')
    values = Matrix{Float64}(undef, length(rows), length(names))
    for (i, row) in enumerate(rows)
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return Dict(String(name) => values[:, k] for (k, name) in enumerate(names))
end

# 기록 최댓값으로 나눈 최대 차이.
sh_cyl_relative(computed, recorded) = maximum(abs, computed .- recorded) / maximum(abs, recorded)

# 꺾은선 신호 (times, values)를 램프의 합으로 만든다. 이름 name의 Sum 블록을 돌려준다.
function sh_cyl_piecewise!(system, name, times, values)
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

function sh_cyl_system(net, inputs)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    for (k, (times, values)) in enumerate(inputs)
        connect!(system, (sh_cyl_piecewise!(system, "net_in$k", times, values), 1), ("net", k))
    end
    return system
end

sh_cyl_simulate(system; absolute_tolerance=1e-9) = simulate(system, BDF(; relative_tolerance=1e-9,
    absolute_tolerance); t_end=2.0, n_steps=400)
sh_cyl_simulate_probe(system) = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9); t_end=2.0,
    n_steps=200)

const SH_CYL_SUPPLY = ([0, 0.3, 1, 1.2, 2], [0, 3e6, 3e6, 2e5, 2e5])
const SH_CYL_MOTION_PA = ([0, 0.5, 1, 2], [1e5, 2e6, 2e6, 5e5])
const SH_CYL_MOTION_PB = ([0, 0.5, 1, 2], [2e5, 2e5, 1e6, 1e6])
const SH_CYL_MOTION_V = ([0, 0.4, 0.8, 1.2, 1.6, 2], [0, 0.2, 0.2, -0.25, -0.25, 0])

# 압력 원천 (입력 1) → 선형 저항 → 마디 node. 센서를 함께 둔다.
function sh_cyl_supply!(net, name, node, resistance)
    add_component!(net, "$(name)_source", HydraulicPressureSource(), "ground", "$(name)_p")
    add_component!(net, "$(name)_resistance", LinearHydraulicResistance(; resistance_Pa_s_m3=resistance),
        "$(name)_p", node)
    return net
end

# 축압기 회로: 압력 원천 → 저항 → 축압기. 출력: 압력 센서.
function sh_cyl_accumulator_case(accumulator, resistance, times, values)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", resistance)
    add_component!(net, "accumulator", accumulator, "a")
    add_component!(net, "sensor", HydraulicPressureSensor(), "a", "ground")
    return sh_cyl_system(net, ((times, values),))
end

# 기계 부하: 질량, 감쇠, 용수철 (없으면 0).
function sh_cyl_load!(net, node; mass=0.0, damping=0.0, stiffness=0.0)
    if mass > 0
        add_component!(net, "mass", Mass(; mass_kg=mass), node)
    end
    if damping > 0
        add_component!(net, "damper", TranslationalDamper(; damping_N_s_m=damping), node, "ground")
    end
    if stiffness > 0
        add_component!(net, "spring", TranslationalSpring(; stiffness_N_m=stiffness), node, "ground")
    end
    return net
end

# 동적 모델 3: 단동 실린더, 질량 5, 감쇠 800, 용수철 1e4, 저항 2e9. 출력: 실린더 센서 (v, x), p_A.
function sh_cyl_single_acting_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 2e9)
    add_component!(net, "cylinder", HydraulicSingleActingCylinder(), "a", "rod", "ground")
    sh_cyl_load!(net, "rod"; mass=5, damping=800, stiffness=1e4)
    add_component!(net, "pressure", HydraulicPressureSensor(), "a", "ground")
    return sh_cyl_system(net, (SH_CYL_SUPPLY,))
end

# 동적 모델 4: 복동 실린더 + 마찰 + 저장조. 출력: 저장조 V, 운동 센서 (v, x), p_A, p_B.
function sh_cyl_friction_reservoir_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 2e9)
    add_component!(net, "cylinder", HydraulicDoubleActingCylinder(; initial_position_m=0.01), "a", "b", "rod", "ground")
    add_component!(net, "friction", HydraulicCylinderFriction(), "a", "b", "rod", "ground")
    add_component!(net, "reservoir", HydraulicReservoir(), "suction", "return")
    add_component!(net, "rb", LinearHydraulicResistance(; resistance_Pa_s_m3=1e9), "b", "return")
    add_component!(net, "rs", LinearHydraulicResistance(; resistance_Pa_s_m3=1e9), "suction", "ground")
    sh_cyl_load!(net, "rod"; mass=10)
    add_component!(net, "force", ControlledForceSource(), "rod", "ground")
    add_component!(net, "motion", TranslationalMotionSensor(; initial_position_m=0.01), "rod", "ground")
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
    return sh_cyl_system(net, (SH_CYL_SUPPLY, ([0, 1.2, 1.3, 2], [0, 0, -300, -300])))
end

# 동적 모델 5: 복동 실린더 + 쿠션 (B쪽, 방향 반대). 출력: 운동 센서 (v, x), p_A, p_B.
function sh_cyl_cushion_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 2e9)
    add_component!(net, "cylinder", HydraulicDoubleActingCylinder(), "a", "b", "rod", "ground")
    cushion = HydraulicCylinderCushion(; orientation=:negative, initial_position_m=-0.1, orifice_area_m2=2e-6,
        opening_table_m=[-102, -90, -89, -11, -10, 2] .* 1e-3, area_table_m2=[9, 9, 9, 9, 0.006, 0.004] .* 1e-4)
    add_component!(net, "cushion", cushion, "ground", "b", "rod", "ground")
    sh_cyl_load!(net, "rod"; mass=20, damping=200)
    add_component!(net, "force", ControlledForceSource(), "rod", "ground")
    add_component!(net, "motion", TranslationalMotionSensor(), "rod", "ground")
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
    return sh_cyl_system(net, (([0, 0.2, 1.2, 1.4, 2], [0, 1e6, 1e6, 0, 0]), ([0, 1.2, 1.4, 2], [0, 0, -400, -400])))
end

# 동적 모델 6: 단순 실린더 2개 (복동, 단동). 출력: 단동 x, 운동 센서 (v, x), p_A, p_C.
function sh_cyl_simple_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 2e9)
    sh_cyl_supply!(net, "c", "c", 1e9)
    add_component!(net, "double", HydraulicDoubleActingSimpleCylinder(), "a", "ground", "rod", "ground")
    add_component!(net, "single", HydraulicSingleActingSimpleCylinder(; stroke_m=0.15, initial_position_m=0.02), "c",
        "rod", "ground")
    sh_cyl_load!(net, "rod"; mass=5, damping=2000)
    add_component!(net, "motion", TranslationalMotionSensor(), "rod", "ground")
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    add_component!(net, "pressure_C", HydraulicPressureSensor(), "c", "ground")
    return sh_cyl_system(net, (SH_CYL_SUPPLY, ([0, 1, 1.2, 2], [0, 0, -9e4, -9e4])))
end

# 동적 모델 7: 회전 작동기 2개 (복동, 단동)를 한 축에. 출력: 축 (ω, θ), p_A, p_B, p_C.
function sh_cyl_rotary_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 1e10)
    add_component!(net, "rb", LinearHydraulicResistance(; resistance_Pa_s_m3=1e10), "b", "ground")
    add_component!(net, "c_source", HydraulicPressureSource(; source_type=:constant, pressure_Pa=1e5), "ground", "pc")
    add_component!(net, "rc", LinearHydraulicResistance(; resistance_Pa_s_m3=1e10), "pc", "c")
    add_component!(net, "double", HydraulicDoubleActingRotaryActuator(; stiffness_N_m_rad=1e4, transition_rad=0.01,
        leakage_coefficient_m3_s_Pa=1e-12), "a", "b", "shaft")
    add_component!(net, "single", HydraulicSingleActingRotaryActuator(; initial_angle_rad=1, stroke_rad=8,
        displacement_m3_rad=2e-5), "c", "shaft")
    add_component!(net, "inertia", Inertia(; inertia_kg_m2=0.05), "shaft")
    add_component!(net, "damper", RotationalDamper(; damping_N_m_s_rad=5), "shaft", "ground")
    add_component!(net, "motion", RotationalMotionSensor(), "shaft", "ground")
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
    add_component!(net, "pressure_C", HydraulicPressureSensor(), "c", "ground")
    return sh_cyl_system(net, (SH_CYL_SUPPLY,))
end

# 동적 모델 8: 원심력, 질량 1, 감쇠 200, 용수철 1e5. 출력: 운동 센서 (v, x).
function sh_cyl_centrifugal_case()
    net = PhysicalNetwork()
    add_component!(net, "force", HydraulicRotatingCylinderForce(), "rod", "ground")
    sh_cyl_load!(net, "rod"; mass=1, damping=200, stiffness=1e5)
    add_component!(net, "motion", TranslationalMotionSensor(), "rod", "ground")
    return sh_cyl_system(net, (([0, 1, 2], [0, 300, 300]),))
end

# 기체 쪽: 고정 국부 제한 (면적 area) → 대기 저장조. 열 포트는 단열.
function sh_cyl_gas_side!(net, area)
    add_component!(net, "restriction", LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=area), "gas",
        "room")
    add_component!(net, "room", ReservoirG(), "room")
    add_component!(net, "insulator", PerfectInsulator(), "heat")
    return net
end

# 동적 모델 9: H-G 작동기 (압축성 켬, x0 0.01), 질량 10, 감쇠 500, 저항 5e8. 출력: 작동기 센서 (v, x), p_A.
function sh_cyl_gas_case()
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 5e8)
    add_component!(net, "actuator", HydraulicGasActuator(; compressibility=true, initial_position_m=0.01), "a", "gas",
        "rod", "ground", "heat")
    sh_cyl_gas_side!(net, 2e-6)
    sh_cyl_load!(net, "rod"; mass=10, damping=500)
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    return sh_cyl_system(net, (([0, 0.3, 1, 1.2, 2], [0, 4e5, 4e5, 0, 0]),))
end

# 속도 강제 탐침 회로: 압력 원천 (1e9 저항) → 실린더, 속도 원천. 출력: 실린더 센서 (있으면), p_A, (p_B).
function sh_cyl_forced_case(cylinder, chamber_count, rotary, speed)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 1e9)
    inputs = Any[SH_CYL_MOTION_PA]
    if chamber_count == 2
        sh_cyl_supply!(net, "t", "b", 1e9)
        push!(inputs, SH_CYL_MOTION_PB)
    end
    hydraulic = chamber_count == 2 ? ("a", "b") : ("a",)
    if rotary
        add_component!(net, "speed", ControlledAngularVelocitySource(), "v", "ground")
        add_component!(net, "cylinder", cylinder, hydraulic..., "v")
    else
        add_component!(net, "speed", ControlledVelocitySource(), "v", "ground")
        add_component!(net, "cylinder", cylinder, hydraulic..., "v", "ground")
    end
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    if chamber_count == 2
        add_component!(net, "pressure_B", HydraulicPressureSensor(), "b", "ground")
    end
    push!(inputs, speed)
    return sh_cyl_system(net, Tuple(inputs))
end

function sh_cyl_forced_gas_case(actuator, speed)
    net = PhysicalNetwork()
    add_component!(net, "fluid", CustomHydraulicFluid(), "a")
    sh_cyl_supply!(net, "s", "a", 1e9)
    add_component!(net, "speed", ControlledVelocitySource(), "v", "ground")
    add_component!(net, "actuator", actuator, "a", "gas", "v", "ground", "heat")
    sh_cyl_gas_side!(net, 1e-5)
    add_component!(net, "pressure_A", HydraulicPressureSensor(), "a", "ground")
    return sh_cyl_system(net, (SH_CYL_MOTION_PA, speed))
end

@testset "505j. Hydraulics (SH) Cylinders, Accumulators, Reservoir" begin
    @testset "1. 매개변수" begin
        @test_throws ArgumentError HydraulicSingleActingCylinder(; initial_position_m=0.2)
        @test_throws ArgumentError HydraulicDoubleActingCylinder(; hard_stop_model=4)
        @test_throws ArgumentError HydraulicDoubleActingRotaryActuator(; leakage_coefficient_m3_s_Pa=-1)
        @test_throws ArgumentError HydraulicGasActuator(; measurement=:from_B)
        @test_throws ArgumentError HydraulicSingleActingSimpleCylinder(; penetration_coefficient_N_s_m2=0)
        @test_throws ArgumentError HydraulicCylinderCushion(; check_opening_pressure_Pa=1e4)
        @test_throws ArgumentError HydraulicCylinderFriction(; breakaway_ratio=0.5)
        @test_throws ArgumentError HydraulicRotatingCylinderForce(; fluid_radius_m=0.2)
        @test_throws ArgumentError HydraulicGasChargedAccumulator(; dead_volume_m3=1)
        @test_throws ArgumentError HydraulicSpringLoadedAccumulator(; maximum_pressure_Pa=1e5)
        @test_throws ArgumentError HydraulicReservoir(; loss_coefficient=0)
        @test HydraulicDoubleActingCylinder(; hard_stop_model=2).actuator.hard_stop.stop.model === :full_undamped
        net = PhysicalNetwork()
        indices = add_component!(net, "x", HydraulicSingleActingRotaryActuator(), "a", "s")
        @test length(indices) == 3
    end

    @testset "2. 식 (탐침 기록)" begin
        worst = 0.0
        frictions = (HydraulicCylinderFriction(), HydraulicCylinderFriction(; preload_force_N=30,
            pressure_coefficient_N_Pa=3e-6, breakaway_ratio=1.8, viscous_coefficient_N_s_m=40,
            transition_coefficient_s_m=25, velocity_threshold_m_s=2e-3))
        for n in 1:2
            record = sh_cyl_record("probe_friction$n")
            force = cylinder_friction_force.(Ref(frictions[n]), record["p_A_Pa"], record["p_B_Pa"], record["v_m_s"])
            worst = max(worst, sh_cyl_relative(force, record["force_N"]))
        end
        println("SH_CYL friction relative=$worst")
        @test worst <= 1e-12

        worst = 0.0
        fluid = HydraulicFluid(; density_kg_m3=850, kinematic_viscosity_m2_s=18e-6)
        reservoirs = (HydraulicReservoir(), HydraulicReservoir(; pressure_Pa=1e5, return_diameter_m=0.012,
            loss_coefficient=2.5))
        for n in 1:2
            record = sh_cyl_record("probe_reservoir$n")
            reservoir = NuriNetwork.with_domain_parameters(reservoirs[n], (fluid, fluid))
            flow = reservoir_return_flow.(Ref(reservoir), record["p_R_Pa"])
            worst = max(worst, sh_cyl_relative(flow, record["q_R_m3_s"]))
            @test maximum(abs, record["p_P_Pa"] .- reservoirs[n].pressure_Pa) <= 1e-6
        end
        println("SH_CYL reservoir relative=$worst")
        @test worst <= 1e-8

        worst = 0.0
        forces = (HydraulicRotatingCylinderForce(), HydraulicRotatingCylinderForce(; outer_radius_m=0.12,
            inner_radius_m=0.03, fluid_radius_m=0.05, density_kg_m3=800, orientation=:negative))
        for n in 1:2
            record = sh_cyl_record("probe_centrifugal_force$n")
            force = sh_rotating_cylinder_force.(Ref(forces[n]), record["w_rad_s"])
            worst = max(worst, sh_cyl_relative(force, record["force_N"]))
        end
        println("SH_CYL centrifugal relative=$worst")
        @test worst <= 1e-12

        # 쿠션: 서 있는 피스톤 2개, 움직이는 피스톤 5개 (보간, 외삽, 방향).
        worst = 0.0
        cushions = (HydraulicCylinderCushion(; initial_position_m=10.5e-3), HydraulicCylinderCushion(;
            initial_position_m=0.03, piston_area_m2=3e-4, orifice_area_m2=2e-6, orifice_discharge_coefficient=0.65,
            opening_table_m=[-2, 5, 20, 60, 80] .* 1e-3, area_table_m2=[0.01, 0.05, 2, 5, 6] .* 1e-4,
            variable_discharge_coefficient=0.6, variable_leakage_area_m2=1e-7, check_area_m2=5e-5,
            check_cracking_pressure_Pa=0.4e5, check_opening_pressure_Pa=2e5, check_discharge_coefficient=0.75,
            check_leakage_area_m2=2e-8))
        settings = ((:linear, :linear, :positive), (:linear, :nearest, :positive), (:smooth, :linear, :positive),
            (:smooth, :nearest, :positive), (:linear, :linear, :negative))
        motion = [HydraulicCylinderCushion(; interpolation=s[1], extrapolation=s[2], orientation=s[3]) for s in settings]
        names = ["probe_cushion1", "probe_cushion2", ["probe_cushion_motion$n" for n in 1:5]...]
        for (k, cushion) in enumerate((cushions..., motion...))
            cushion = NuriNetwork.with_domain_parameters(cushion, (fluid, fluid, nothing, nothing))
            record = sh_cyl_record(names[k])
            flows = cylinder_cushion_flows.(Ref(cushion), record["p_A_Pa"], record["p_B_Pa"], record["x_m"])
            for (i, column) in enumerate(("q_fixed_m3_s", "q_variable_m3_s", "q_check_m3_s"))
                worst = max(worst, sh_cyl_relative(getindex.(flows, i), record[column]))
            end
            force = cushion.orientation * cushion.piston_area_m2 .* record["p_A_Pa"]
            worst = max(worst, sh_cyl_relative(force, record["force_N"]))
        end
        println("SH_CYL cushion relative=$worst")
        @test worst <= 1e-12

        worst = 0.0
        gas = (HydraulicGasChargedAccumulator(), HydraulicGasChargedAccumulator(; capacity_m3=9e-3,
            dead_volume_m3=1.5e-3, preload_pressure_Pa=5e5, specific_heat_ratio=1.2, stiffness_Pa_m3=2e10,
            penetration_Pa_s_m6=3e10), HydraulicGasChargedAccumulator())
        spring = (HydraulicSpringLoadedAccumulator(; capacity_m3=6e-3), HydraulicSpringLoadedAccumulator(;
            capacity_m3=7e-3, preload_pressure_Pa=5e5, maximum_pressure_Pa=2e6, stiffness_Pa_m3=2e10,
            penetration_Pa_s_m6=3e10), HydraulicSpringLoadedAccumulator())
        for n in 1:3
            for (label, accumulator) in (("gas", gas[n]), ("spring", spring[n]))
                record = sh_cyl_record("probe_$(label)_accumulator$n")
                pressure = accumulator_pressure.(Ref(accumulator), record["volume_m3"], record["q_m3_s"])
                worst = max(worst, sh_cyl_relative(pressure, record["p_Pa"]))
            end
        end
        println("SH_CYL accumulator relative=$worst")
        @test worst <= 1e-12

        # 단순 실린더: 기록 x, v, p로 힘과 유량.
        worst = 0.0
        other = (stroke_m=0.08, initial_position_m=0.03, penetration_coefficient_N_s_m2=1e10, orientation=:negative)
        doubles = (HydraulicDoubleActingSimpleCylinder(), HydraulicDoubleActingSimpleCylinder(; area_A_m2=2e-3,
            area_B_m2=7e-4, other...))
        singles = (HydraulicSingleActingSimpleCylinder(), HydraulicSingleActingSimpleCylinder(; other...))
        for n in 1:2
            record = sh_cyl_record("probe_double_acting_simple$n")
            cylinder = doubles[n]
            s = cylinder.orientation
            stop = simple_cylinder_stop_force.(Ref(cylinder), record["x_m"], record["v_m_s"])
            force = s .* (cylinder.area_A_m2 .* record["p_A_Pa"] .- cylinder.area_B_m2 .* record["p_B_Pa"] .+ stop)
            worst = max(worst, sh_cyl_relative(force, record["force_N"]))
            worst = max(worst, sh_cyl_relative(s * cylinder.area_A_m2 .* record["v_m_s"], record["q_A_m3_s"]))
            worst = max(worst, sh_cyl_relative(s * cylinder.area_B_m2 .* record["v_m_s"], record["q_B_m3_s"]))
            record = sh_cyl_record("probe_single_acting_simple$n")
            cylinder = singles[n]
            s = cylinder.orientation
            stop = simple_cylinder_stop_force.(Ref(cylinder), record["x_m"], record["v_m_s"])
            force = s .* (cylinder.area_A_m2 .* record["p_A_Pa"] .+ stop)
            worst = max(worst, sh_cyl_relative(force, record["force_N"]))
            worst = max(worst, sh_cyl_relative(s * cylinder.area_A_m2 .* record["v_m_s"], record["q_m3_s"]))
            @test maximum(abs, record["output_m"] .- record["x_m"]) <= 1e-12
        end
        println("SH_CYL simple relative=$worst")
        @test worst <= 1e-12
    end

    @testset "3. 속도 강제 회로 (탐침 기록)" begin
        transition = 2e-3
        for n in 1:3
            model = (:smooth, :full_undamped, :full_damped)[n]
            single = HydraulicSingleActingCylinder(; hard_stop_model=model, transition_m=transition,
                initial_position_m=0.02, initial_pressure_Pa=3e5)
            record = sh_cyl_record("probe_single_acting$n")
            result = sh_cyl_simulate_probe(sh_cyl_forced_case(single, 1, false, SH_CYL_MOTION_V))
            error_p = sh_cyl_relative(result.outputs["net"][3, :], record["p_A_Pa"])
            error_x = sh_cyl_relative(result.outputs["net"][2, :], record["x_m"])
            println("SH_CYL single_acting$n p_A relative=$error_p x relative=$error_x")
            @test error_p <= 1e-6
            @test error_x <= 1e-7
            double = HydraulicDoubleActingCylinder(; hard_stop_model=model, transition_m=transition,
                orientation=:negative, initial_position_m=0.04, initial_pressure_A_Pa=3e5, initial_pressure_B_Pa=5e5,
                specific_heat_ratio=1.3)
            record = sh_cyl_record("probe_double_acting$n")
            speed = (SH_CYL_MOTION_V[1], -SH_CYL_MOTION_V[2])
            result = sh_cyl_simulate_probe(sh_cyl_forced_case(double, 2, false, speed))
            error_a = sh_cyl_relative(result.outputs["net"][1, :], record["p_A_Pa"])
            error_b = sh_cyl_relative(result.outputs["net"][2, :], record["p_B_Pa"])
            println("SH_CYL double_acting$n p_A relative=$error_a p_B relative=$error_b")
            @test error_a <= 1e-6
            @test error_b <= 1e-6
        end
        speed = ([0, 0.4, 0.8, 1.2, 1.6, 2], [0, 8, 8, -9, -9, 0])
        for n in 1:3
            parameters = (hard_stop_model=n, initial_angle_rad=1, leakage_coefficient_m3_s_Pa=1e-10,
                transition_rad=0.05, stiffness_N_m_rad=1e4, orientation=n == 2 ? :negative : :positive)
            record = sh_cyl_record("probe_single_acting_rotary$n")
            result = sh_cyl_simulate_probe(sh_cyl_forced_case(HydraulicSingleActingRotaryActuator(; parameters...), 1,
                true, speed))
            error_p = sh_cyl_relative(result.outputs["net"][1, :], record["p_A_Pa"])
            println("SH_CYL single_acting_rotary$n p_A relative=$error_p")
            @test error_p <= 1e-6
            record = sh_cyl_record("probe_double_acting_rotary$n")
            result = sh_cyl_simulate_probe(sh_cyl_forced_case(HydraulicDoubleActingRotaryActuator(; parameters...), 2,
                true, speed))
            error_a = sh_cyl_relative(result.outputs["net"][1, :], record["p_A_Pa"])
            error_b = sh_cyl_relative(result.outputs["net"][2, :], record["p_B_Pa"])
            println("SH_CYL double_acting_rotary$n p_A relative=$error_a p_B relative=$error_b")
            @test error_a <= 1e-6
            @test error_b <= 1e-6
        end
        speed = ([0, 0.2, 0.8, 1.2, 1.8, 2], [0, 0.11875, 0.11875, -0.13375, -0.13375, 0])
        variants = ((compressibility=false,), (compressibility=true,), (compressibility=true, orientation=:negative,
            measurement=:from_zero, initial_pressure_A_Pa=2e5, piston_area_B_m2=0.008, environment_spec=:specified,
            environment_pressure_Pa=0.09e6))
        for n in 1:3
            actuator = HydraulicGasActuator(; initial_position_m=0.01, variants[n]...)
            sign = n == 3 ? -1 : 1
            record = sh_cyl_record("probe_hydraulic_gas$n")
            result = sh_cyl_simulate_probe(sh_cyl_forced_gas_case(actuator, (speed[1], sign .* speed[2])))
            error_p = sh_cyl_relative(result.outputs["net"][3, :], record["p_A_Pa"])
            error_x = sh_cyl_relative(result.outputs["net"][2, :], record["output_m"])
            println("SH_CYL hydraulic_gas$n p_A relative=$error_p output relative=$error_x")
            @test error_p <= 1e-5
            @test error_x <= 1e-6
        end
    end

    @testset "4. 동적 시험 모델 9개 (회로망)" begin
        # (기록 이름, 회로, 비교: (출력 행, 기록 열, 한계)).
        cases = (
            ("gas_accumulator", () -> sh_cyl_accumulator_case(HydraulicGasChargedAccumulator(), 1e9,
                [0, 0.5, 1, 1.5, 2], [4e6, 9e6, 9e6, 1.5e6, 1.5e6]), ((1, "p_Pa", 1e-7),)),
            ("spring_accumulator", () -> sh_cyl_accumulator_case(HydraulicSpringLoadedAccumulator(), 5e8,
                [0, 0.5, 1, 1.5, 2], [2.25e6, 6e6, 6e6, 5e5, 5e5]), ((1, "p_Pa", 1e-7),)),
            ("single_acting", sh_cyl_single_acting_case, ((3, "p_A_Pa", 1e-6), (2, "x_m", 1e-6), (1, "v_m_s", 1e-6))),
            ("double_acting_friction_reservoir", sh_cyl_friction_reservoir_case, ((1, "reservoir_volume_m3", 1e-9),
                (3, "x_m", 1e-6), (2, "v_m_s", 1e-5), (4, "p_A_Pa", 1e-6), (5, "p_B_Pa", 1e-5))),
            ("double_acting_cushion", sh_cyl_cushion_case, ((2, "x_m", 1e-5), (1, "v_m_s", 1e-4), (3, "p_A_Pa", 1e-5),
                (4, "p_B_Pa", 1e-4))),
            ("simple_cylinders", sh_cyl_simple_case, ((1, "x_single_m", 1e-6), (3, "x_m", 1e-6), (2, "v_m_s", 1e-6),
                (4, "p_A_Pa", 1e-6), (5, "p_C_Pa", 1e-6))),
            ("rotary_actuators", sh_cyl_rotary_case, ((2, "angle_rad", 1e-6), (1, "w_rad_s", 1e-6), (3, "p_A_Pa", 1e-6),
                (4, "p_B_Pa", 1e-6), (5, "p_C_Pa", 1e-6))),
            ("centrifugal_force", sh_cyl_centrifugal_case, ((2, "x_m", 1e-7), (1, "v_m_s", 1e-6))),
            ("hydraulic_gas", sh_cyl_gas_case, ((2, "x_m", 1e-5), (1, "v_m_s", 1e-4), (3, "p_A_Pa", 1e-4))))
        for (name, build, checks) in cases
            record = sh_cyl_record(name)
            # 축압기 체적 (≈5e-3 m³) 오차 1e-9 m³가 압력 수 Pa가 되므로 절대 허용 오차를 줄인다.
            tolerance = occursin("accumulator", name) ? 1e-13 : 1e-9
            result = sh_cyl_simulate(build(); absolute_tolerance=tolerance)
            for (row, column, limit) in checks
                error = sh_cyl_relative(result.outputs["net"][row, :], record[column])
                println("SH_CYL $name $column relative=$error")
                @test error <= limit
            end
        end
    end

    @testset "5. 케이스 파일" begin
        cylinder = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_double_acting_cylinder",
            "hard_stop_model" => "full_damped", "orientation" => "negative", "initial_position_m" => 0.02))
        @test cylinder.actuator.hard_stop.stop.model === :full_damped
        cushion = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_cylinder_cushion",
            "interpolation" => "smooth", "opening_table_m" => [0.0, 0.01, 0.02], "area_table_m2" => [1e-6, 1e-5, 2e-5]))
        @test cushion.area_curve isa SmoothCurve
        accumulator = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_gas_charged_accumulator",
            "initial_volume_m3" => 1e-3))
        @test accumulator.initial_volume_m3 == 1e-3
    end
end
