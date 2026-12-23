# 작업 501m: 부분 충전 관 (TL)의 매개변수 검사, 케이스 파일 등록, Simscape 탐침 기록 재현.
using NuriODE: BDF
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "partially_filled_pipe_tl_fixtures.jl"))

# 탐침 회로: 지정 압력·온도 저장조 (면적 0.02)를 포트 A와 B에 붙이고 AL을 상수로 둔다. 물 표, 섞인 공기 0.
# 출력: ṁ_B [kg/s], 관 수위 [m], B 절점 온도 [K].
const PARTIALLY_FILLED_TL_PROBE_CASES = (
    # 잠김, 흐름이 한 방향으로 계속.
    S3=(pipe=(;), pa=101325.0, pb=101325.0 + 45000, ta=313.15, tb=288.15, level=5.0, al=1.0, t_end=4.0),
    # 드러남, 넘침.
    O1=(pipe=(;), pa=101325.0, pb=101325.0 + 60000, ta=313.15, tb=288.15, level=4.0, al=-1.0, t_end=4.0),
    # 잠김, 중력 거의 없음, 관 온도 280 K → 360 K (에너지 저장 항, 숨은 압력 p̃).
    G1=(pipe=(gravity_m_s2=1e-6, initial_temperature_K=280.0), pa=101325.0 + 30000, pb=101325.0, ta=360.0, tb=360.0,
        level=5.0, al=1.0, t_end=4.0),
    # 드러남, 중력 거의 없음, B에서 340 K 물로 채움 (질량 항).
    G3=(pipe=(gravity_m_s2=1e-6, initial_temperature_K=290.0), pa=101325.0, pb=101325.0 + 5000, ta=313.15, tb=340.0,
        level=1.0, al=-1.0, t_end=0.6),
    # 드러남, 기본 중력, B에서 340 K 물로 채움 (자유 수면 일 p_A dV/dt).
    G4=(pipe=(initial_temperature_K=290.0,), pa=101325.0, pb=101325.0 + 40000, ta=313.15, tb=340.0, level=1.0,
        al=-1.0, t_end=0.5))

function partially_filled_tl_probe_outputs(case)
    water = merge(PartiallyFilledPipeTLFixtures.ThermalLiquidPipeFixtures.thermal_liquid_water_table_keywords(), (air_fraction=0.0,))
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; water...), "na")
    add_component!(network, "tank_a", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=case.pa,
        reservoir_temperature_K=case.ta, area_m2=0.02), "na")
    add_component!(network, "tank_b", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=case.pb,
        reservoir_temperature_K=case.tb, area_m2=0.02), "nb")
    add_component!(network, "flow_b", FlowRateSensorTL(; energy_flow=false), "nb", "b")
    pipe = PartiallyFilledPipeTL(; initial_level_m=case.level, initial_temperature_K=303.15,
        initial_pressure_Pa=(case.pa + case.pb) / 2, case.pipe...)
    add_component!(network, "pipe", pipe, "na", "b")
    add_component!(network, "state_b", PressureTemperatureSensorTL(; pressure=false, temperature=true), "b")
    system = BlockSystem()
    add_block!(system, "level", Constant(case.al))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("level", 1), ("net", 1))
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(system, method; t_end=case.t_end, n_steps=400)
    return result.outputs["net"]
end

function partially_filled_tl_probe_record(name)
    path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_partially_filled_pipe_tl_probe_$name.csv")
    header, rows... = readlines(path)
    columns = split(header, ',')
    records = Matrix{Float64}(undef, length(rows), length(columns))
    for (i, row) in enumerate(rows)
        records[i, :] = parse.(Float64, split(row, ','))
    end
    column(label) = records[:, findfirst(isequal(label), columns)]
    return (flow_b=column("mdot_B[kg/s]"), level=column("level[m]"), temperature_b=column("B.T[K]"))
end

@testset "501m. 부분 충전 관 (TL)" begin
    @testset "1. 매개변수" begin
        pipe = PartiallyFilledPipeTL()
        @test pipe.geometry.length_m == 5
        @test pipe.initial_temperature_K == 293.15
        @test isnothing(pipe.initial_pressure_Pa)
        @test NuriNetwork.initial_states(pipe) == [5.0, 293.15, 101325.0]
        @test NuriNetwork.initial_states(PartiallyFilledPipeTL(; initial_pressure_Pa=2e5))[3] == 2e5
        @test NuriNetwork.component_internals(pipe) == 6
        @test_throws ArgumentError PartiallyFilledPipeTL(; initial_temperature_K=0)
        @test_throws ArgumentError PartiallyFilledPipeTL(; initial_pressure_Pa=-1)
        @test_throws ArgumentError PartiallyFilledPipeTL(; initial_level_m=6)
        component = NuriNetwork.network_component_from_params(Dict("type" => "partially_filled_pipe_tl",
            "initial_temperature_K" => 300, "initial_level_m" => 2))
        @test component.initial_temperature_K == 300
        @test component.geometry.initial_level_m == 2
    end

    @testset "2. Simscape 탐침 기록 재현" begin
        # 측정 최대 (유량 상대 3.4e-9 (G4), 수위 2.4e-9 m (G4), B 온도 1.5e-7 K (G1))의 약 4배.
        # 드러난 관의 B 온도는 들어오는 물의 온도라 관 에너지 식은 TPF2 (3.0 s 부근 역류)가 확인한다.
        for (name, case) in pairs(PARTIALLY_FILLED_TL_PROBE_CASES)
            outputs = partially_filled_tl_probe_outputs(case)
            record = partially_filled_tl_probe_record(String(name))
            flow_error = maximum(abs, outputs[1, :] .- record.flow_b) / maximum(abs, record.flow_b)
            level_error = maximum(abs, outputs[2, :] .- record.level)
            temperature_error = maximum(abs, outputs[3, :] .- record.temperature_b)
            println("PARTIALLY_FILLED_TL_PROBE $name flow=$flow_error level=$level_error temperature=$temperature_error")
            @test flow_error <= 1.4e-8
            @test level_error <= 1e-8
            @test temperature_error <= 7e-7
        end
    end
end
