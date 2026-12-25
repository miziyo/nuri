# 작업 508d Heat Exchanger (TL-MA)의 시험:
# 기하 기본값, 열 계산 (대칭, 배치, 응결), 야코비안 (차분 비교, 마른 벽과 젖은 벽), 회로망 정상 상태, 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

# 부품 하나의 잔차와 야코비안. z = (절점 10개, 내부 15개), x = 상태 5개.
function tl_ma_residual(component, z, x)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:10), 11:N, 1:5, 1:0, 1:3, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), 0)
    return residual, jacobian
end

function tl_ma_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = tl_ma_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = tl_ma_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = tl_ma_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 시험점: 열액체 ṁ_1 (A → B), 습공기 ṁ_2 (A → B), 물 온도, 공기 온도·비습도.
function tl_ma_point(liquid_flow, air_flow, water_K, air_K, humidity)
    liquid_pressure = 2.0e5
    air_pressure = 101325.0
    nodes = [liquid_pressure + 50, water_K + 1, liquid_pressure - 50, water_K - 1,
        air_pressure + 2, air_K - 1, humidity, air_pressure - 2, air_K + 1, humidity * 0.99]
    liquid_internals = [liquid_flow, 1e5 * liquid_flow, water_K + 0.5, -liquid_flow, -1e5 * liquid_flow,
        water_K - 0.5, -300.0]
    air_internals = [air_flow, 3e4 * air_flow, humidity * air_flow, -air_flow, -3e4 * air_flow,
        -humidity * air_flow]
    z = [nodes; liquid_internals; water_K; air_internals; 300.0]
    x = [liquid_pressure, water_K, air_pressure, air_K, humidity * 0.995]
    return z, x
end

const TL_MA_WATER = water_thermal_liquid_predefined()

function tl_ma_component(; keywords...)
    component = HeatExchangerTLMA(; keywords...)
    air = NuriNetwork.DEFAULT_MOIST_AIR
    return NuriNetwork.with_domain_parameters(component, (TL_MA_WATER, TL_MA_WATER, TL_MA_WATER, TL_MA_WATER,
        air, air, air, air, air, air))
end

# 쪽 회로: 저장조 → 유량원 → 블록 → 저장조 (면적 100 m²).
function tl_ma_network_outputs(component; liquid_flow, air_flow, water_K, air_K, relative_humidity)
    network = PhysicalNetwork()
    add_component!(network, "water", ThermalLiquidSettingsTL(TL_MA_WATER), "s1")
    add_component!(network, "ra1", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=2.0e5,
        reservoir_temperature_K=water_K, area_m2=100), "s1")
    add_component!(network, "src1", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=liquid_flow,
        area_m2=100), "s1", "a1")
    add_component!(network, "rb1", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=2.0e5 - 1,
        reservoir_temperature_K=water_K, area_m2=100), "b1")
    reservoir(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
        temperature_spec=:specified, reservoir_temperature_K=air_K, humidity_spec=:relative_humidity,
        humidity_value=relative_humidity, area_m2=100)
    add_component!(network, "air", MoistAirPropertiesMA(), "s2")
    add_component!(network, "ra2", reservoir(101325.0), "s2")
    add_component!(network, "src2", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=air_flow,
        area_A_m2=100, area_B_m2=100), "s2", "a2")
    add_component!(network, "rb2", reservoir(101325.0 - 1), "b2")
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=200.0, n_steps=4)
    return result.outputs["net"][:, end]
end

@testset "508d. Heat Exchanger (TL-MA)" begin
    @testset "1. 기하 기본값과 매개변수 검사" begin
        tubes = heat_exchanger_geometry()
        @test tubes.kind === :tubes
        @test tubes.area_m2 ≈ 25 * π * 0.05^2 / 4
        @test tubes.wall_area_m2 ≈ 25 * π * 0.05
        @test tubes.volume_m3 ≈ tubes.area_m2
        bank = heat_exchanger_geometry(; flow_geometry=:bank)
        @test bank.area_m2 ≈ 0.5
        @test bank.wall_area_m2 ≈ 25 * π * 0.05
        @test bank.conduction_length_m ≈ 0.15
        generic = heat_exchanger_geometry(; flow_geometry=:generic)
        @test generic.hydraulic_diameter_m ≈ 4 * 0.05 / 2
        @test_throws ArgumentError heat_exchanger_geometry(; flow_geometry=:plates)
        @test_throws ArgumentError heat_exchanger_geometry(; flow_geometry=:bank, bank_transverse_pitch_m=0.04)
        @test_throws ArgumentError HeatExchangerTLMA(; liquid=(; flow_geometry=:bank))
        @test_throws ArgumentError HeatExchangerTLMA(; flow_arrangement=:shell)
        component = HeatExchangerTLMA()
        @test NuriNetwork.port_domains(component)[1] === NuriNetwork.ThermalLiquid
        @test NuriNetwork.component_internals(component) == 15
        @test NuriNetwork.component_states(component) == 5
    end

    @testset "2. 열 계산: 부호, 배치, 응결" begin
        component = tl_ma_component()
        hot = tl_ma_heat(component, 0.3, 330.0, 329.0, 2e5, 0.3, 293.0, 0.005, 295.0, 0.005, 101325.0)
        @test hot.heat_W > 0
        @test hot.condensation_kg_s == 0
        @test !hot.wet
        equal = tl_ma_heat(component, 0.3, 300.0, 300.0, 2e5, 0.3, 300.0, 0.005, 300.0, 0.005, 101325.0)
        @test abs(equal.heat_W) < 1e-9
        counter = tl_ma_heat(tl_ma_component(; flow_arrangement=:counter), 0.3, 330.0, 329.0, 2e5, 0.3, 293.0,
            0.005, 295.0, 0.005, 101325.0)
        parallel = tl_ma_heat(tl_ma_component(; flow_arrangement=:parallel), 0.3, 330.0, 329.0, 2e5, 0.3, 293.0,
            0.005, 295.0, 0.005, 101325.0)
        @test counter.effectiveness >= hot.effectiveness >= parallel.effectiveness
        # 찬 물과 습한 공기: 벽이 이슬점 아래라 응결하고, 습윤 계산이 습공기를 더 식힌다.
        wet = tl_ma_heat(component, 0.3, 283.0, 284.0, 2e5, 0.3, 308.0, 0.03, 306.0, 0.029, 101325.0)
        @test wet.wet
        @test wet.heat_W < 0
        @test wet.condensation_kg_s > 0
        @test wet.wall_temperature_K < 308.0
        # Simscape 기록 (508d_hx_tlma의 nominal, m2x0.3 행)의 상태에서 열, NTU, C_r.
        for (air_flow, outlet_K, water_Pa, air_inlet_K, air_outlet_K, air_Pa, heat_W, ntu, ratio) in (
                (0.3, 332.069966174, 91325.0205792, 292.840830505, 297.29720379, 101324.869441, 1354.15711348,
                    0.116983031335, 0.241924350419),
                (0.09, 332.661304241, 91325.0204781, 293.122121494, 299.852839935, 101324.98952, 612.440765183,
                    0.178137338265, 0.0728314271709))
            record = tl_ma_heat(component, 0.3, 333.149576526, outlet_K, water_Pa, air_flow, air_inlet_K,
                0.00721071874789, air_outlet_K, 0.00721071874789, air_Pa)
            @test record.heat_W ≈ heat_W rtol = 1e-3
            @test record.ntu ≈ ntu rtol = 1e-5
            @test record.ratio ≈ ratio rtol = 1e-5
        end
        # 5줄 관군의 압력 손실 (508d_hx_tlma의 nominal, m2x3 행, 입구·출구 평균 물성).
        for (air_flow, temperatures, pressure, drop_Pa) in (
                (0.3, (292.840830505, 297.29720379), 101324.869441, 0.261117),
                (0.9, (290.413348649, 293.21639627), 101323.678058, 2.64388))
            properties = [(pressure / (NuriNetwork.moist_air_gas_constant(component.air, 0.00721071874789) * T),
                NuriNetwork.tl_ma_air_properties(component.air, T, 0.00721071874789)[2]) for T in temperatures]
            density, viscosity = map((u, v) -> (u + v) / 2, properties...)
            @test NuriNetwork.heat_exchanger_pressure_loss(component.air_geometry, air_flow, density, viscosity) ≈
                drop_Pa rtol = 3e-3
        end
        # 젖은 공기의 기준 온도: 포화 공기의 엔탈피 (건조 공기 1 kg당)가 입구 엔탈피와 같다.
        air = component.air
        wet_bulb, equivalent = NuriNetwork.tl_ma_wet_state(air, 101325.0, 312.79, 0.0418358, 1.0)
        @test NuriNetwork.tl_ma_saturated_enthalpy(air, 101325.0, wet_bulb, 1.0) ≈
            NuriNetwork.tl_ma_dry_basis_enthalpy(air, 312.79, 0.0418358)
        @test wet_bulb < 312.79
        @test equivalent > 1005
    end

    @testset "3. 야코비안 (차분 비교)" begin
        for (liquid_flow, air_flow) in ((0.3, 0.3), (-0.2, 0.4), (0.3, -0.3))
            dry = tl_ma_component()
            z, x = tl_ma_point(liquid_flow, air_flow, 330.0, 295.0, 0.005)
            @test isempty(tl_ma_jacobian_mismatches(dry, z, x))
            z, x = tl_ma_point(liquid_flow, air_flow, 283.0, 308.0, 0.03)
            @test isempty(tl_ma_jacobian_mismatches(dry, z, x))
        end
    end

    @testset "4. 회로망 정상 상태: 에너지 보존, 열 방향, 응결" begin
        # Simscape 기록 비교는 benchmarks/lib_fluid_systems/bench_heat_exchanger_tl_ma.jl (41행).
        outputs = tl_ma_network_outputs(tl_ma_component(); liquid_flow=0.3, air_flow=0.3, water_K=293.15,
            air_K=303.15, relative_humidity=0.0)
        @test outputs[1] + outputs[2] ≈ 0 atol = 1e-6
        @test outputs[1] > 0
        @test outputs[3] == 0
        wet = tl_ma_network_outputs(tl_ma_component(); liquid_flow=0.3, air_flow=0.3, water_K=283.15,
            air_K=308.15, relative_humidity=0.9)
        @test wet[1] > 0
        @test wet[3] > 0
    end

    @testset "5. 케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}(
            "type" => "heat_exchanger_tl_ma", "flow_arrangement" => "counter", "ma_flow_geometry" => "generic",
            "tl_tube_count" => 10, "ma_fouling_m2K_W" => 0.0, "saturation_humidity" => 0.9))
        @test component isa HeatExchangerTLMA
        @test component.flow_arrangement === :counter
        @test component.air_geometry.kind === :generic
        @test component.liquid.flow.area_m2 ≈ 10 * π * 0.05^2 / 4
        @test component.saturation_humidity == 0.9
    end
end
