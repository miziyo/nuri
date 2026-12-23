# 작업 505h: Hydraulics (SH) 국부 저항 6개의 식을 Simscape 탐침 기록과 대조한다.
# 기록과 변형 목록은 benchmarks/matlab/simscape_lib_fluid_systems_sh_local_resistances_probe.m의 `variants`와 같다.
using NuriODE: BDF

# Custom Hydraulic Fluid 기본값 (Simscape 탐침과 같다).
const SH_PROBE_FLUID = HydraulicFluid(; density_kg_m3=850, kinematic_viscosity_m2_s=18e-6, bulk_modulus_Pa=0.8e9,
    air_fraction=0.005)

function sh_probe_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_sh_$name.csv")
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(rows), length(split(header, ',')))
    for (i, row) in enumerate(rows)
        records[i, :] = parse.(Float64, split(row, ','))
    end
    return records
end

function sh_elbow_variants()
    reynolds = (laminar_spec=:reynolds, critical_reynolds=80)
    list = Any[(;), reynolds, (laminar_pressure_ratio=0.9,)]
    for diameter in (5, 7.5, 10, 15, 20, 25, 32, 40, 50, 65, 80, 100)
        push!(list, (diameter_m=diameter / 1000,))
    end
    for angle in (5, 15, 30, 45, 60, 75)
        push!(list, (angle_deg=angle,))
    end
    for angle in (5, 15, 22.5, 30, 37.5, 45, 60, 75, 90)
        push!(list, (elbow_type=:miter, angle_deg=angle))
    end
    push!(list, (elbow_type=:miter, diameter_m=0.05))
    push!(list, (elbow_type=:miter, diameter_m=0.05, angle_deg=45))
    for diameter in (6, 9, 12, 18, 22, 28, 36, 45, 55, 60, 70, 75, 90)
        push!(list, (diameter_m=diameter / 1000,))
    end
    return [HydraulicElbow(; keywords...) for keywords in list]
end

function sh_gradual_variants()
    list = Any[(;), (laminar_spec=:reynolds,), (correction_factor=1.7,), (large_diameter_m=0.04,),
        (small_diameter_m=0.015, large_diameter_m=0.018)]
    for angle in (5, 10, 20, 44, 45, 46, 60, 90, 120, 150, 179)
        push!(list, (cone_angle_deg=angle,))
    end
    push!(list, (cone_angle_deg=60, large_diameter_m=0.04, correction_factor=1.7))
    return [HydraulicGradualAreaChange(; keywords...) for keywords in list]
end

function sh_local_variants()
    list = ((;), (laminar_spec=:reynolds,), (forward_loss=1.5, reverse_loss=6),
        (forward_loss=1.5, reverse_loss=6, laminar_spec=:reynolds), (area_m2=5e-4, forward_loss=0.3,
            laminar_pressure_ratio=0.9))
    return [HydraulicLocalResistance(; keywords...) for keywords in list]
end

function sh_sudden_variants()
    list = ((;), (laminar_spec=:reynolds,), (correction_factor=1.7,), (large_diameter_m=0.04,),
        (small_diameter_m=0.015, large_diameter_m=0.018))
    return [HydraulicSuddenAreaChange(; keywords...) for keywords in list]
end

function sh_bend_variants()
    list = Any[(;), (diameter_m=0.02,), (diameter_m=0.05, bend_radius_m=0.2), (roughness_m=2e-4,),
        (critical_reynolds=700,)]
    for ratio in (1, 1.5, 2, 3, 5, 6, 8, 10, 12, 14, 16, 20)
        push!(list, (bend_radius_m=ratio / 100,))
    end
    for angle in (10, 30, 45, 60, 120, 180)
        push!(list, (angle_deg=angle,))
    end
    for diameter in (1, 2, 3, 4, 110, 125, 140, 150, 175, 200, 225, 250, 300, 350, 400, 450, 500, 600, 800)
        push!(list, (diameter_m=diameter / 1000, bend_radius_m=4 * diameter / 1000))
    end
    for ratio in (1.2, 1.75, 2.5, 3.5, 7, 9, 11, 13, 15, 18)
        push!(list, (bend_radius_m=ratio / 100,))
    end
    return [HydraulicPipeBend(; keywords...) for keywords in list]
end

function sh_tjunction_variants()
    losses = (loss_ab=1.1, loss_ba=1.2, loss_aa1=1.3, loss_a1a=1.4, loss_a1b=1.5, loss_ba1=1.6)
    list = ((;), losses, (losses..., branch_diameter_m=0.006), (losses..., branch_diameter_m=0.006,
        laminar_spec=:reynolds), (losses..., main_diameter_m=0.02))
    return [HydraulicTJunction(; keywords...) for keywords in list]
end

# 열마다 최대 절대 차이를 그 열 기록의 최대 크기로 나눈 값의 최댓값.
function sh_column_error(computed, recorded)
    return maximum(abs, computed .- recorded) / maximum(abs, recorded)
end

# p_avg + p_atm < 0인 줄 (평균 절대 압력이 음, 물리적으로 없는 상태)은 압력비 방식 비교에서 뺀다.
sh_physical_row(pressure_a, pressure_b) = (pressure_a + pressure_b) / 2 + 101325 > 0

@testset "505h. SH 국부 저항" begin
    @testset "1. 매개변수" begin
        @test HydraulicElbow().law.forward_loss ≈ 30 * 0.029 * (0.0148 * 90 - 3.9716e-5 * 90^2)
        @test_throws ArgumentError HydraulicElbow(; diameter_m=0.2)
        @test_throws ArgumentError HydraulicElbow(; angle_deg=100)
        @test_throws ArgumentError HydraulicGradualAreaChange(; large_diameter_m=0.005)
        @test_throws ArgumentError HydraulicPipeBend(; bend_radius_m=0.005)
        @test_throws ArgumentError HydraulicLocalResistance(; interpolation=:cubic, model=:tabulated)
        @test NuriNetwork.component_internals(HydraulicLocalResistance(; model=:tabulated)) == 1
        @test NuriNetwork.component_internals(HydraulicPipeBend(; compressibility=true)) == 4
    end

    @testset "2. 압력 강제 기록 (공통 저항 식)" begin
        cases = (("elbow", sh_elbow_variants()), ("gradual_area_change", sh_gradual_variants()),
            ("local_resistance", sh_local_variants()), ("sudden_area_change", sh_sudden_variants()))
        for (name, components) in cases
            record = sh_probe_record(name)
            worst = 0.0
            for (n, component) in enumerate(components)
                rows = [i for i in axes(record, 1) if sh_physical_row(record[i, 1], record[i, 2])]
                computed = [sh_resistance_flow(component.law, SH_PROBE_FLUID, record[i, 1], record[i, 2]) for i in rows]
                worst = max(worst, sh_column_error(computed, record[rows, 2 + n]))
            end
            println("SH_LOCAL_RESISTANCE $name flow=$worst")
            @test worst <= 1e-12
        end
        record = sh_probe_record("t_junction")
        worst = 0.0
        for (n, component) in enumerate(sh_tjunction_variants())
            paths = ((component.main, 1, 2), (component.branch, 1, 3), (component.branch_to_b, 3, 2))
            for (k, (law, from, to)) in enumerate(paths)
                computed = [sh_resistance_flow(law, SH_PROBE_FLUID, record[i, from], record[i, to]) for i in axes(record, 1)]
                worst = max(worst, sh_column_error(computed, record[:, 3 + 3 * (n - 1) + k]))
            end
        end
        println("SH_LOCAL_RESISTANCE t_junction flow=$worst")
        @test worst <= 1e-12
    end

    @testset "3. 표 방식 (유량 강제)" begin
        cases = (("local_resistance_table", HydraulicLocalResistance), ("gradual_area_change_table",
            HydraulicGradualAreaChange), ("sudden_area_change_table", HydraulicSuddenAreaChange))
        for (name, constructor) in cases
            record = sh_probe_record(name)
            worst = 0.0
            n = 0
            for interpolation in (:linear, :smooth, :smooth)
                for extrapolation in (:linear, :nearest)
                    n += 1
                    component = constructor(; model=:tabulated, interpolation, extrapolation)
                    computed = [sh_table_pressure_drop(component.law, SH_PROBE_FLUID, q)[1] for q in record[:, 1]]
                    worst = max(worst, sh_column_error(computed, record[:, 1 + n]))
                end
            end
            println("SH_LOCAL_RESISTANCE $name drop=$worst")
            @test worst <= 1e-12
        end
    end

    @testset "4. Pipe Bend (관 + 굽힘 저항)" begin
        record = sh_probe_record("pipe_bend")
        worst_pipe = 0.0
        worst_bend = 0.0
        for (n, component) in enumerate(sh_bend_variants())
            bend = HydraulicPipeBend(component.area_m2, component.diameter_m, component.length_m,
                component.roughness_term, component.bend, component.half_bend, false, 0.0, SH_PROBE_FLUID)
            # 압력 차 1 Pa 초과인 줄 (작은 차이는 뺄셈 반올림이 크다).
            rows = [i for i in axes(record, 1) if abs(record[i, 1] - record[i, 2]) > 1]
            flows = record[rows, 1 + 2n]
            middles = record[rows, 2 + 2n]
            pipe_drops = record[rows, 1] .- middles
            computed_drops = [sh_pipe_bend_friction(bend, q, bend.length_m) for q in flows]
            worst_pipe = max(worst_pipe, sh_column_error(computed_drops, pipe_drops))
            computed_flows = [sh_resistance_flow(bend.bend, SH_PROBE_FLUID, middles[k], record[rows[k], 2])
                for k in eachindex(rows)]
            worst_bend = max(worst_bend, sh_column_error(computed_flows, flows))
        end
        println("SH_PIPE_BEND pipe=$worst_pipe bend=$worst_bend")
        @test worst_pipe <= 1e-9
        @test worst_bend <= 1e-9
    end

    @testset "5. Pipe Bend 압축성 (회로망)" begin
        record = sh_probe_record("pipe_bend_compressible")
        modulus = [sh_bulk_modulus(SH_PROBE_FLUID, p) for p in record[:, 5]]
        modulus_error = sh_column_error(modulus, record[:, 8])
        println("SH_PIPE_BEND bulk_modulus=$modulus_error")
        @test modulus_error <= 1e-10
        # A로 들어가는 유량 q_A = −u, u는 (0, 0), (1e-4, 0), (2e-3, 1e-3), (4e-3, 1e-3), (8e-3, −5e-4), (1e-2, 0)을 잇는 직선.
        network = PhysicalNetwork()
        add_component!(network, "fluid", CustomHydraulicFluid(), "a")
        add_component!(network, "drive", HydraulicFlowRateSource(), "a", "ground")
        add_component!(network, "bend", HydraulicPipeBend(; compressibility=true, initial_pressure_Pa=2e5), "a", "ground")
        add_component!(network, "chamber_pressure", HydraulicPressureSensor(), "a", "ground")
        system = BlockSystem()
        knots = ((1e-4, 1e-3 / 1.9e-3), (2e-3, -1e-3 / 1.9e-3), (4e-3, -1.5e-3 / 4e-3), (8e-3, 1.5e-3 / 4e-3 + 5e-4 / 2e-3),
            (1e-2, -5e-4 / 2e-3))
        for (k, (start, slope)) in enumerate(knots)
            add_block!(system, "ramp$k", Ramp(; slope, start_time_s=start))
        end
        add_block!(system, "sum", Sum(fill(1, length(knots))))
        for k in eachindex(knots)
            connect!(system, ("ramp$k", 1), ("sum", k))
        end
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("sum", 1), ("net", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-8); t_end=0.01, n_steps=200)
        pressure_a = result.outputs["net"][1, :]
        rows = 3:size(record, 1)
        pressure_error = maximum(abs, pressure_a[rows] .- record[rows, 3])
        println("SH_PIPE_BEND compressible p_A error=$pressure_error Pa (max $(maximum(abs, record[rows, 3])))")
        @test pressure_error <= 1e-3
    end

    @testset "6. 회로망과 케이스 파일" begin
        # 압력 원천 3e5 Pa → 엘보 → 기준. 회로망 유량 = sh_resistance_flow.
        for component in (HydraulicElbow(), HydraulicLocalResistance(; model=:tabulated), HydraulicPipeBend(),
                HydraulicSuddenAreaChange(), HydraulicGradualAreaChange())
            network = PhysicalNetwork()
            add_component!(network, "fluid", CustomHydraulicFluid(), "a")
            add_component!(network, "source", HydraulicPressureSource(; source_type=:constant, pressure_Pa=3e5),
                "ground", "a")
            add_component!(network, "sensor", HydraulicFlowRateSensor(), "a", "b")
            add_component!(network, "resistance", component, "b", "ground")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            flow = simulate(system, BDF(); t_end=1e-3, n_steps=1).outputs["net"][1, end]
            if component isa HydraulicPipeBend
                @test flow > 0
            elseif component isa HydraulicLocalResistance
                drop, _ = sh_table_pressure_drop(component.law, SH_PROBE_FLUID, flow)
                @test drop ≈ 3e5 rtol = 1e-8
            else
                @test flow ≈ sh_resistance_flow(component.law, SH_PROBE_FLUID, 3e5, 0.0) rtol = 1e-10
            end
        end
        component = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_elbow",
            "elbow_type" => "miter", "angle_deg" => 45))
        @test component.law.forward_loss ≈ 0.029 * 15
        component = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_local_resistance",
            "model" => "tabulated", "interpolation" => "linear", "reynolds_table" => [-100, 100],
            "loss_table" => [3, 2]))
        @test component isa HydraulicLocalResistance
        @test sh_table_pressure_drop(component.law, SH_PROBE_FLUID, 1e-3)[1] ≈
            sh_table_pressure_drop(HydraulicLocalResistance(; model=:tabulated, interpolation=:linear,
                reynolds_table=[-100, 100], loss_table=[3, 2]).law, SH_PROBE_FLUID, 1e-3)[1]
        component = NuriNetwork.network_component_from_params(Dict("type" => "hydraulic_pipe_bend",
            "compressibility" => true, "initial_pressure_Pa" => 2e5))
        @test component.compressibility
        @test component.initial_pressure_Pa == 2e5
    end
end
