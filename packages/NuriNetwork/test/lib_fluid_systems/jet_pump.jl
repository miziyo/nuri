# 작업 503h: 제트 펌프 (IL, TL)의 식 (Simscape 탐침 기록 재현, 노즐 압력 하한 포함), 매개변수 검사, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "jet_pump_fixtures.jl"))
using .JetPumpFixtures

# 세 포트 압력을 지정 저장조로 강제하고 정상 유량을 푼다.
function jet_pump_probe_flows(keywords, bulk_modulus, pressures)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; density_kg_m3=870, bulk_modulus_Pa=bulk_modulus,
        kinematic_viscosity_m2_s=2e-5, air_fraction=0), "a")
    add_component!(network, "drive", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=pressures[1]), "a")
    add_component!(network, "suction", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=pressures[2]), "s")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=pressures[3]), "b")
    add_component!(network, "drive_flow", FlowRateSensorIL(), "a", "a2")
    add_component!(network, "suction_flow", FlowRateSensorIL(), "s", "s2")
    add_component!(network, "pump", JetPumpIL(; keywords...), "a2", "s2", "b")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, DormandPrince(); t_end=1.0, n_steps=1)
    return result.outputs["net"][:, end]
end

# 열액체: 세 포트 압력·온도를 지정 저장조로 강제하고 정상 유량과 에너지 유량을 푼다.
function jet_pump_tl_probe_flows(keywords, pressures, temperatures)
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; JetPumpFixtures.thermal_liquid_water_table_keywords()...),
        "a")
    for (k, node) in enumerate(("a", "s", "b"))
        add_component!(network, "reservoir_$node", ReservoirTL(; pressure_spec=:specified,
            reservoir_pressure_Pa=pressures[k], reservoir_temperature_K=temperatures[k]), node)
        add_component!(network, "flow_$node", FlowRateSensorTL(; energy_flow=true), node, node * "2")
    end
    add_component!(network, "pump", JetPumpTL(; keywords...), "a2", "s2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(); t_end=1.0, n_steps=1)
    return result.outputs["net"][:, end]
end

@testset "503h. 제트 펌프 (IL, TL)" begin
    @testset "1. Simscape 탐침 기록 재현 (ṁ_A, ṁ_S)" begin
        cases = (IL_default=(JET_PUMP.J1, 1.5e9), IL_soft=(JET_PUMP.J1, 5e7), IL_other=(JET_PUMP.J2, 5e7),
            IL_small=(JET_PUMP.J1, 1.5e9))
        for name in keys(cases)
            keywords, bulk_modulus = getproperty(cases, name)
            lines = readlines(joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_jet_pump_probe_$name.csv"))
            header = split(lines[1], ',')
            rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
            column(label) = [row[findfirst(==(label), header)] for row in rows]
            pressures = zip(column("A_p_[Pa]"), column("S_p_[Pa]"), column("B_p_[Pa]"))
            flows = [jet_pump_probe_flows(keywords, bulk_modulus, p) for p in pressures]
            drive = column("mdot_A_[kg/s]")
            suction = column("mdot_S_[kg/s]")
            @test maximum(abs.(getindex.(flows, 1) .- drive) ./ max.(abs.(drive), 1e-6)) < 1e-9
            @test maximum(abs.(getindex.(flows, 2) .- suction) ./ max.(abs.(suction), 1e-6)) < 1e-9
        end
    end
    @testset "1b. Simscape 탐침 기록 재현 (TL: ṁ, Φ)" begin
        # Simscape 기본 물 표는 Nuri 물 표와 밀도가 5e-5쯤 달라 (PC 확인) 유량 3.4e-5, 에너지 유량 1.3e-4까지 차이가 난다.
        for (name, keywords) in (("TL_default", JET_PUMP.J1), ("TL_other", JET_PUMP.J2))
            lines = readlines(joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_jet_pump_probe_$name.csv"))
            header = split(lines[1], ',')
            rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
            column(label) = [row[findfirst(==(label), header)] for row in rows]
            pressures = zip(column("A_p_[Pa]"), column("S_p_[Pa]"), column("B_p_[Pa]"))
            temperatures = zip(column("A_T_[K]"), column("S_T_[K]"), column("B_T_[K]"))
            flows = [jet_pump_tl_probe_flows(keywords, p, t) for (p, t) in zip(pressures, temperatures)]
            for (index, label, floor, limit) in ((1, "mdot_A_[kg/s]", 1e-3, 5e-5), (2, "Phi_A_[W]", 1e3, 2e-4),
                    (3, "mdot_S_[kg/s]", 1e-3, 5e-5), (4, "Phi_S_[W]", 1e3, 2e-4), (6, "Phi_B_[W]", 1e3, 2e-4))
                recorded = column(label)
                @test maximum(abs.(getindex.(flows, index) .- recorded) ./ max.(abs.(recorded), floor)) < limit
            end
        end
    end
    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError JetPumpIL(; nozzle_area_m2=0)
        @test_throws ArgumentError JetPumpIL(; nozzle_throat_ratio=1)
        @test_throws ArgumentError JetPumpIL(; diffuser_ratio=1.2)
        @test_throws ArgumentError JetPumpIL(; nozzle_loss=-0.1)
        @test_throws ArgumentError JetPumpIL(; minimum_nozzle_pressure_Pa=0)
        geometry = JetPumpIL().geometry
        @test geometry.throat_area_m2 ≈ 4e-4
        @test geometry.suction_area_m2 ≈ 3e-4
        @test_throws ArgumentError JetPumpTL(; suction_loss=-1)
    end
    @testset "3. 기준해 대조" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in JET_PUMP_MODELS
            result = simulate(build_jet_pump_system(name), method; t_end=JET_PUMP_END_S, n_steps=JET_PUMP_STEPS)
            reference = jet_pump_reference(name)
            @test jet_pump_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
end
