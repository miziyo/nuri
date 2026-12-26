# 작업 400·401의 기본 부품과 선택값, 회로 풀이를 케이스 파일과 Julia API에서 비교한다.
module ValveCaseTests

using Test
using NuriCore
using NuriNetwork
using NuriSystem
using NuriODE: BDF

const ORIFICES = (
    "orifice_il" => OrificeIL,
    "spool_orifice_il" => SpoolOrificeIL,
    "variable_overlapping_orifice_il" => VariableOverlappingOrificeIL,
    "annular_leakage_il" => AnnularLeakageIL,
    "fixed_orifice_h" => FixedOrificeH,
    "variable_orifice_h" => VariableOrificeH,
    "fixed_orifice_empirical_h" => FixedOrificeEmpiricalH,
    "fixed_orifice_with_fluid_inertia_h" => FixedOrificeWithFluidInertiaH,
    "annular_orifice_h" => AnnularOrificeH,
    "journal_bearing_pressure_fed_h" => JournalBearingPressureFedH,
    "orifice_variable_area_round_holes_h" => OrificeVariableAreaRoundHolesH,
    "orifice_variable_area_slot_h" => OrificeVariableAreaSlotH,
    "variable_orifice_between_round_holes_h" => VariableOrificeBetweenRoundHolesH,
    "orifice_g" => OrificeG,
    "orifice_tl" => OrificeTL,
    "orifice_ma" => OrificeMA,
    "orifice_2p" => Orifice2P,
    "flow_coefficient_valve_tl" => FlowCoefficientValveTL,
)

# 배열을 가진 부품도 안쪽 필드의 값까지 비교한다.
function same_component(left, right)
    if typeof(left) != typeof(right)
        return false
    end
    if left isa AbstractArray || left isa Number || left isa Symbol || !isstructtype(typeof(left))
        return isequal(left, right)
    end
    return all(key -> same_component(getfield(left, key), getfield(right, key)), fieldnames(typeof(left)))
end

function case_component(kind; parameters...)
    data = Dict{String, Any}("type" => kind)
    for (key, value) in parameters
        data[string(key)] = value
    end
    return NuriNetwork.network_component_from_params(data)
end

@testset "400·401 오리피스와 유량 계수 밸브" begin
    for (kind, constructor) in ORIFICES
        @testset "$kind" begin
            @test same_component(case_component(kind), constructor())
            @test_throws ArgumentError case_component(kind; unknown_key=1)
        end
    end
    table = case_component("orifice_il"; parameterization="flow_table",
        opening_table_m=[0, 0.005], pressure_drop_table_Pa=[-1e6, 1e6],
        flow_table_m3_s=[[0, 0], [-2e-4, 2e-4]])
    @test same_component(table, OrificeIL(; parameterization=:flow_table,
        opening_table_m=[0.0, 0.005], pressure_drop_table_Pa=[-1e6, 1e6], flow_table_m3_s=[0 0; -2e-4 2e-4]))
    @test same_component(case_component("orifice_g"; orifice_type="constant", area_m2=5e-5),
        OrificeG(; orifice_type=:constant, area_m2=5e-5))
    @test same_component(case_component("spool_orifice_il"; opening_orientation="negative", hole_count=3),
        SpoolOrificeIL(; opening_orientation=:negative, hole_count=3))
    @test_throws ArgumentError case_component("orifice_tl"; opening_orientation=1)
    @test_throws ArgumentError case_component("orifice_il"; flow_table_m3_s=[[1, 2], [3]])
end

function api_system()
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "valve", OrificeIL(; orifice_type=:constant, area_m2=6e-6), "n1", "n2")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=1e5), "n2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

@testset "오리피스를 지나는 등온 액체의 유량" begin
    mktempdir() do directory
        path = joinpath(directory, "orifice.toml")
        write(path, """
            [case]
            name = "orifice"
            solver = "system"

            [simulation]
            method = "bdf"
            relative_tolerance = 1e-8
            absolute_tolerance = 1e-11
            t_end = 0.05
            n_steps = 5

            [[block]]
            name = "net"
            type = "physical_network"

            [[block.component]]
            name = "inlet"
            type = "reservoir_il"
            nodes = ["n0"]
            pressure_spec = "specified"
            reservoir_pressure = 3e5

            [[block.component]]
            name = "sensor"
            type = "flow_rate_sensor_il"
            nodes = ["n0", "n1"]

            [[block.component]]
            name = "valve"
            type = "orifice_il"
            nodes = ["n1", "n2"]
            orifice_type = "constant"
            area_m2 = 6e-6

            [[block.component]]
            name = "outlet"
            type = "reservoir_il"
            nodes = ["n2"]
            pressure_spec = "specified"
            reservoir_pressure = 1e5
            """)
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        expected = simulate(api_system(), method; t_end=0.05, n_steps=5)
        result = run_case(load_case(path))
        @test result == expected
        @test result.outputs["net"][1, end] > 0
    end
end

end
