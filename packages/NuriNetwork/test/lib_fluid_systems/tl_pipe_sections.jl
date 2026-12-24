# 작업 501k: Fluids Pipe (TL)의 남은 선택지 (열전달 4방식, 단면 모양, 유연한 벽, 관성과 유연한 벽, 압축성 없음).
# 기준은 PC Simscape 기록 (benchmarks/data/simscape_lib_fluid_systems_tl_pipe_501k_*.csv)이다.
using NuriODE: BDF

# 물 표, 섞인 공기 0 (tl_pipes.jl이 먼저 읽은 501j 도우미).
const TL_SECTION_WATER = TLPipeOptionsFixtures.water_keywords()

# 공통 단면: 사용자 지정 S 1e-4 m², D_h 0.0113 m, 길이 4 m, 시작 2.5e5 Pa, 320 K.
const TL_SECTION_BASE = (length_m=4.0, geometry=:custom, area_m2=1e-4, hydraulic_diameter_m=0.0113,
    initial_pressure_Pa=2.5e5, initial_temperature_K=320.0)

# 동적 기록 회로의 입력 (시각 [s], 값). 압력 [Pa], 온도 [K].
const TL_SECTION_SUPPLY = (pa=([0, 0.5, 1, 1.5, 2], [2.8e5, 1.2e6, 1.2e6, 4e5, 6e5]),
    ta=([0, 0.5, 1, 2], [330, 330, 345, 335]), pb=([0, 1, 1.5, 2], [2.5e5, 2.5e5, 1.5e5, 2e5]),
    tb=([0, 2], [310, 310]), th=([0, 1, 2], [350, 350, 300]))

# K1: 분할 2, 관성, 높이 +2 m, 선형 탄성 벽, Dittus-Boelter.
# K2: 공칭 마찰, 면적 이득 벽 + 열팽창 + 벽 시간 상수, 공칭 열전달, 분할마다 시작 압력.
# K3: 압축성 없음, 높이 −3 m, Colburn. 시작 p*는 Simscape처럼 첫 내부 압력 (2.65e5 Pa)을 준다.
# K4: 분할 3, 표 마찰, 지름 이득 벽, Nusselt 표.
const TL_SECTION_CASES = (
    K1=(segments=2, fluid_inertia=true, initial_mass_flow_kg_s=0.05, elevation_gain_m=2.0, wall=:linear_elastic,
        wall_thickness_m=0.001, youngs_modulus_Pa=0.5e9, heat_transfer=:dittus_boelter, roughness_m=15e-6),
    K2=(segments=2, friction=:nominal, wall=:area, area_gain_m2_Pa=2e-12, thermal_expansion=true,
        wall_expansion_1_K=200e-6, wall_time_constant_s=0.05, nominal_mass_flow_kg_s=[0.05, 0.3],
        nominal_pressure_drop_Pa=[4e3, 5e4], heat_nominal_inlet_temperature_K=[300, 320],
        heat_nominal_outlet_temperature_K=[318, 330], heat_nominal_wall_temperature_K=[320, 360],
        heat_transfer=:nominal, initial_pressure_Pa=[4.9e5, 3.7e5], initial_temperature_K=[320.0, 320.0]),
    K3=(dynamic_compressibility=false, initial_pressure_Pa=2.65e5, elevation_gain_m=-3.0, heat_transfer=:colburn,
        roughness_m=15e-6),
    K4=(segments=3, friction=:tabulated, wall=:diameter, diameter_gain_m_Pa=1e-9, heat_transfer=:nusselt_table,
        nusselt_reynolds_table=[100, 1000, 20000], nusselt_prandtl_table=[2.5, 3.0, 3.4],
        nusselt_table=[4 5 6; 8 10 13; 100 130 150]))

# 측정 최대 상대 차이 (K1 6.7e-9, K2 1.3e-8, K3 7.9e-10, K4 1.35e-8)의 약 4배.
const TL_SECTION_LIMITS = (K1=3e-8, K2=5e-8, K3=4e-9, K4=6e-8)

# 탐침 기록의 열 이름별 값.
function tl_section_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_tl_pipe_501k_$name.csv")
    header, rows... = readlines(path)
    columns = split(header, ',')
    values = Matrix{Float64}(undef, length(rows), length(columns))
    for (i, row) in enumerate(rows)
        values[i, :] = parse.(Float64, split(row, ','))
    end
    return Dict(String(label) => values[:, k] for (k, label) in enumerate(columns))
end

# 꺾은선 신호 (times, values)를 램프의 합으로 만든다. 이름 name의 Sum 블록을 돌려준다.
function tl_section_piecewise!(system, name, times, values)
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

# 저장조 A → 유량 센서 → 관 → 유량 센서 → 저장조 B, 관 열 포트는 온도 원천과 열 유량 센서.
# 출력 행: ṁ_A, Φ_A, ṁ_B, Φ_B, Q_H, (분할이 여럿이면 첫 분할 끝 p, T).
function tl_section_outputs(name)
    options = TL_SECTION_CASES[name]
    supply = TL_SECTION_SUPPLY
    if name == :K2
        supply = merge(supply, (pa=([0, 0.5, 1, 1.5, 2], [6e5, 1.2e6, 1.2e6, 6e5, 8e5]),))
    end
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; TL_SECTION_WATER...), "a")
    add_component!(network, "ra", ReservoirTL(; pressure_input=true, temperature_input=true, area_m2=1e-4), "a")
    add_component!(network, "fa", FlowRateSensorTL(; energy_flow=true), "a", "a2")
    add_component!(network, "pipe", FluidsPipeTL(; TL_SECTION_BASE..., options...), "a2", "b2", "h")
    add_component!(network, "fb", FlowRateSensorTL(; energy_flow=true), "b", "b2")
    add_component!(network, "rb", ReservoirTL(; pressure_input=true, temperature_input=true, area_m2=1e-4), "b")
    add_component!(network, "src", ControlledTemperatureSource(), "ground", "hs")
    add_component!(network, "q", HeatFlowRateSensor(), "hs", "h")
    if get(options, :segments, 1) > 1
        add_component!(network, "s1", PressureTemperatureSensorTL(; temperature=true), "pipe/s1")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, key) in enumerate((:pa, :ta, :pb, :tb, :th))
        times, values = getproperty(supply, key)
        connect!(system, (tl_section_piecewise!(system, "in$k", times, values), 1), ("net", k))
    end
    method = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12)
    result = simulate(system, method; t_end=2.0, n_steps=400)
    return permutedims(result.outputs["net"])
end

tl_section_relative(computed, recorded) = maximum(abs, computed .- recorded) / maximum(abs, recorded)

# 탐침 기록의 각 시각에서 블록의 열 유량 식을 다시 계산한다 (회로 없이).
function tl_section_probe_heat_error(name, options)
    record = tl_section_record(name)
    fluid = NuriNetwork.domain_parameter_source(ThermalLiquidSettingsTL(; TL_SECTION_WATER...))
    pipe = FluidsPipeTL(; length_m=4.0, geometry=:custom, area_m2=1e-4, hydraulic_diameter_m=0.0113, options...)
    section = NuriNetwork.with_domain_parameters(pipe.segment, (fluid, fluid, fluid, fluid, nothing))
    base = section.base.pipe
    heat = similar(record["t_s"])
    for i in eachindex(heat)
        heat[i] = NuriNetwork.fluids_pipe_tl_heat_flow(section, base.area_m2, base.hydraulic_diameter_m,
            record["segment.mdot_A[kg/s]"][i], record["segment.mdot_B[kg/s]"][i], record["segment.A.T[K]"][i],
            record["segment.B.T[K]"][i], record["segment.H.T[K]"][i], record["segment.p_I[Pa]"][i],
            record["segment.T_I[K]"][i])
    end
    return tl_section_relative(heat, record["segment.Q_H[W]"])
end

@testset "501k. Fluids Pipe (TL) 남은 선택지" begin
    @testset "1. 매개변수와 갈래" begin
        @test FluidsPipeTL().segment isa PipeTL
        @test FluidsPipeTL(; heat_transfer=:colburn).segment isa FluidsPipeSectionTL
        @test FluidsPipeTL(; wall=:area).segment isa FluidsPipeSectionTL
        @test FluidsPipeTL(; geometry=:annular, inner_diameter_m=0.01, outer_diameter_m=0.02).segment isa
              FluidsPipeSectionTL
        @test FluidsPipeTL(; dynamic_compressibility=false).segment isa FluidsPipeIncompressibleTL
        @test NuriNetwork.fluids_pipe_roughness(:commercial, nothing) == 1.52e-6
        @test NuriNetwork.fluids_pipe_roughness(:cast_iron, nothing) == 2.59e-4
        @test NuriNetwork.fluids_pipe_roughness(:steel, 3e-5) == 3e-5
        pipe = FluidsPipeTL(; segments=2, wall=:area, initial_pressure_Pa=[3e5, 2e5])
        @test length(pipe.sections) == 2
        @test_throws ArgumentError FluidsPipeTL(; heat_transfer=:unknown)
        @test_throws ArgumentError FluidsPipeTL(; wall=:unknown)
        @test_throws ArgumentError FluidsPipeTL(; roughness_spec=:unknown)
        @test_throws ArgumentError FluidsPipeTL(; segments=2, initial_pressure_Pa=[3e5, 2e5, 1e5])
        @test_throws ArgumentError FluidsPipeTL(; heat_transfer=:colburn, colburn_reynolds_table=[100, 50, 1000])
        @test_throws ArgumentError FluidsPipeTL(; wall=:linear_elastic, youngs_modulus_Pa=0)
        component = NuriNetwork.network_component_from_params(Dict("type" => "fluids_pipe_tl",
            "heat_transfer" => "colburn", "wall" => "area", "roughness_spec" => "steel"))
        @test component.segment isa FluidsPipeSectionTL
        @test component.segment.heat_transfer == :colburn
    end

    @testset "2. Simscape 열전달 탐침 (식만)" begin
        # 측정 최대 2e-13.
        nominal = (heat_nominal_inlet_temperature_K=[300, 320], heat_nominal_outlet_temperature_K=[318, 330],
            heat_nominal_wall_temperature_K=[320, 360])
        probes = (
            probe_heat_dittus_boelter1=(heat_transfer=:dittus_boelter,),
            probe_heat_dittus_boelter2=(heat_transfer=:dittus_boelter, dittus_boelter_coefficient=0.03,
                dittus_boelter_reynolds_power=0.75, dittus_boelter_prandtl_power=0.3, laminar_nusselt=4.4,
                laminar_reynolds=1500, turbulent_reynolds=6000, shape_factor=50),
            probe_heat_colburn1=(heat_transfer=:colburn,),
            probe_heat_colburn2=(heat_transfer=:colburn, colburn_reynolds_table=[200, 1000, 5000, 20000],
                colburn_factor_table=[0.03, 0.01, 0.006, 0.003]),
            probe_heat_nusselt1=(heat_transfer=:nusselt_table,),
            probe_heat_nusselt2=(heat_transfer=:nusselt_table, nusselt_reynolds_table=[100, 1000, 20000],
                nusselt_prandtl_table=[2.5, 3.0, 3.4], nusselt_table=[4 5 6; 8 10 13; 100 130 150]),
            probe_heat_nominal1=(heat_transfer=:nominal,),
            probe_heat_nominal2=(heat_transfer=:nominal, nominal...),
            probe_heat_nominal3=(heat_transfer=:nominal, friction=:nominal, nominal...))
        for (name, options) in pairs(probes)
            heat_error = tl_section_probe_heat_error(String(name), options)
            println("TL_SECTION_HEAT $name $heat_error")
            @test heat_error <= 1e-11
        end
    end

    @testset "3. Simscape 단면 모양 탐침 (층류 마찰, 층류 Nusselt)" begin
        # 환형, 직사각형, 타원, 삼각형 54개. 측정 최대 1.3e-10 (가장 얇은 환형의 열 유량).
        record = readlines(joinpath(REPO, "benchmarks", "data",
            "simscape_lib_fluid_systems_tl_pipe_501k_probe_shapes.csv"))
        fluid = NuriNetwork.domain_parameter_source(ThermalLiquidSettingsTL(; TL_SECTION_WATER...))
        worst_loss = 0.0
        worst_heat = 0.0
        for row in record[2:end]
            shape, a, b, flow_a, flow_b, temperature_a, temperature_b, temperature_h, temperature_i, pressure_i,
            loss_a, heat_h = parse.(Float64, split(row, ','))
            geometry = (geometry=:triangular, side_length_m=a, vertex_angle_deg=b)
            if shape == 1
                geometry = (geometry=:annular, inner_diameter_m=a, outer_diameter_m=b)
            elseif shape == 2
                geometry = (geometry=:rectangular, width_m=a, height_m=b)
            elseif shape == 3
                geometry = (geometry=:elliptical, major_axis_m=a, minor_axis_m=b)
            end
            # Re가 층류 범위라 Dittus-Boelter 선택은 층류 Nusselt만 쓴다 (단면 갈래로 보내려고 고른다).
            pipe = FluidsPipeTL(; length_m=4.0, heat_transfer=:dittus_boelter, geometry...)
            section = NuriNetwork.with_domain_parameters(pipe.segment, (fluid, fluid, fluid, fluid, nothing))
            base = section.base.pipe
            density = NuriNetwork.tl_density(fluid, temperature_i, pressure_i).value
            viscosity = NuriNetwork.tl_dynamic_viscosity(fluid, temperature_i, pressure_i).value
            loss = NuriNetwork.fluids_tl_half_loss(section.base, flow_a, density, viscosity)
            heat = NuriNetwork.fluids_pipe_tl_heat_flow(section, base.area_m2, base.hydraulic_diameter_m, flow_a,
                flow_b, temperature_a, temperature_b, temperature_h, pressure_i, temperature_i)
            worst_loss = max(worst_loss, abs(loss / loss_a - 1))
            worst_heat = max(worst_heat, abs(heat / heat_h - 1))
        end
        println("TL_SECTION_SHAPES loss=$worst_loss heat=$worst_heat")
        @test worst_loss <= 1e-12
        @test worst_heat <= 5e-10
    end

    @testset "4. Simscape 동적 기록 K1–K4" begin
        for (name, limit) in pairs(TL_SECTION_LIMITS)
            outputs = tl_section_outputs(name)
            record = tl_section_record(String(name))
            count = get(TL_SECTION_CASES[name], :segments, 1)
            first_prefix = "segment1."
            last_prefix = "segment$(count)."
            heat = zeros(size(outputs, 1))
            if count == 1
                first_prefix = "segment."
                last_prefix = "segment."
                heat = record["segment.Q_H[W]"]
            else
                for i in 1:count
                    heat = heat .+ record["segment$(i).Q_H[W]"]
                end
            end
            errors = [tl_section_relative(outputs[:, 1], record[first_prefix * "mdot_A[kg/s]"]),
                tl_section_relative(outputs[:, 2], record[first_prefix * "Phi_A[W]"]),
                tl_section_relative(outputs[:, 3], record[last_prefix * "mdot_B[kg/s]"]),
                tl_section_relative(outputs[:, 5], heat)]
            if count > 1
                push!(errors, tl_section_relative(outputs[:, 6], record["segment1.B.p[Pa]"]))
                push!(errors, tl_section_relative(outputs[:, 7], record["segment1.B.T[K]"]))
            end
            println("TL_SECTION_DYNAMIC $name $(maximum(errors))")
            @test maximum(errors) <= limit
        end
    end
end
