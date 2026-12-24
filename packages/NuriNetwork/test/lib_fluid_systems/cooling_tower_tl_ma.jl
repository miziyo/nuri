# 작업 508d Cooling Tower (TL-MA)의 시험:
# 명목 보정 (명목 조건에서 Q_N을 되돌림), 충전재 식의 성질, 야코비안 (차분 비교), 회로망 정상 상태의 질량·에너지 보존,
# 팬 일률, 역류, 케이스 파일.
using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Test

const COOLING_TOWER_AIR_INPUTS = [30.0, 101325.0, 307.43, 298.71]

# 부품 하나의 잔차와 야코비안. z = (절점 4개, 내부 9개), x = 상태 2개, u = 입력 4개.
function cooling_tower_residual(component, z, x, u)
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:4), 5:N, 1:2, 1:length(u), 1:4, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, u, 0.0), 0)
    return residual, jacobian
end

function cooling_tower_jacobian_mismatches(component, z, x, u)
    N = length(z)
    _, jacobian = cooling_tower_residual(component, z, x, u)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(abs(z[k]), 1e-3)
        residual_plus, _ = cooling_tower_residual(component, setindex!(copy(z), z[k] + h, k), x, u)
        residual_minus, _ = cooling_tower_residual(component, setindex!(copy(z), z[k] - h, k), x, u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-4 .* abs.(difference_jacobian) .+ 1e-5 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 시험점: 물 42.7 kg/s가 308.15 K로 들어오고 수조는 302.5 K다.
function cooling_tower_point(liquid_flow)
    nodes = [101325.0, 308.15, 101000.0, 302.5]
    internals = [liquid_flow, 1.46e5 * liquid_flow, 308.15, -liquid_flow, -1.23e5 * liquid_flow, 302.5,
        1.0e6, 0.4, 302.9]
    return vcat(nodes, internals), [1593.0, 302.5]
end

# 회로: 저장조 → 유량원 → A1, B1 → 유량원 → 저장조 (수조가 없으면 B1 → 저장조).
function cooling_tower_network(component, mass_flow; inputs=COOLING_TOWER_AIR_INPUTS, t_end=3000.0)
    network = PhysicalNetwork()
    add_component!(network, "ra", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
        reservoir_temperature_K=308.15, area_m2=100), "s")
    add_component!(network, "src", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow, area_m2=100),
        "s", "a")
    add_component!(network, "tower", component, "a", "b")
    if component.basin
        add_component!(network, "drain", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=mass_flow,
            area_m2=100), "b", "c")
        add_component!(network, "rb", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
            reservoir_temperature_K=308.15, area_m2=100), "c")
    else
        add_component!(network, "rb", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=101325.0,
            reservoir_temperature_K=308.15, area_m2=100), "b")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (index, value) in enumerate(inputs)
        add_block!(system, "u$index", Constant(value))
        connect!(system, ("u$index", 1), ("net", index))
    end
    return simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-10); t_end=t_end, n_steps=4)
end

liquid_enthalpy(T, p) = NuriNetwork.cooling_tower_liquid_enthalpy(NuriNetwork.DEFAULT_THERMAL_LIQUID, T, p)

@testset "508d Cooling Tower (TL-MA)" begin
    tower = CoolingTowerTLMA()
    air = tower.air

    @testset "명목 보정: 명목 조건에서 Q_c = Q_N" begin
        # 명목: 물 154 m³/h, 35 → 29.44 °C, 공기 34.28 °C, 습구 25.56 °C, C_r = 1 (C_MA = C_TL).
        pressure = 101325.0
        inlet_K = 308.15
        outlet_K = 302.59
        liquid_flow = 154 / 3600 * NuriNetwork.tl_density(NuriNetwork.DEFAULT_THERMAL_LIQUID, inlet_K, pressure).value
        nominal_heat = liquid_flow * (liquid_enthalpy(inlet_K, pressure) - liquid_enthalpy(outlet_K, pressure))
        humidity = NuriNetwork.moist_air_specific_humidity(air, pressure, 307.43, :wet_bulb_temperature, 298.71)
        state = (; pressure, temperature=307.43, humidity, dry_flow=tower.nominal_air_flow_kg_s, volumetric=0.0)
        result = cooling_tower_fill(tower, liquid_flow, inlet_K, outlet_K, state)
        @test result.ratio ≈ 1 rtol=1e-9
        @test result.heat_W ≈ nominal_heat rtol=1e-9
    end

    @testset "충전재 식" begin
        pressure = 101325.0
        humidity = NuriNetwork.moist_air_specific_humidity(air, pressure, 307.43, :wet_bulb_temperature, 298.71)
        state = (; pressure, temperature=307.43, humidity, dry_flow=33.5, volumetric=30.0)
        result = cooling_tower_fill(tower, 42.7, 308.15, 302.5, state)
        # 0 < ε < 1, 증발이 있고, 물이 잃는 에너지 Q_c = Q + h_TL(T_eff) E.
        @test 0 < result.effectiveness < 1
        @test result.evaporation_kg_s > 0
        @test result.heat_W ≈ result.output_heat_W +
            liquid_enthalpy(result.effective_K, pressure) * result.evaporation_kg_s rtol=1e-12
        # 물이 공기 습구 온도보다 따뜻하면 T_eff는 입구와 습구 사이다.
        @test 298.71 < result.effective_K < 308.15
        # 공기 유량이 늘면 열이 는다. 물이 들어오지 않으면 Q = E = 0이다.
        more_air = cooling_tower_fill(tower, 42.7, 308.15, 302.5, merge(state, (; dry_flow=60.0)))
        @test more_air.heat_W > result.heat_W
        reverse = cooling_tower_fill(tower, -42.7, 308.15, 302.5, state)
        @test reverse.heat_W == 0
        @test reverse.evaporation_kg_s == 0
        # 교차류 ε는 C_r → 0에서 1 − e^(−NTU)이다.
        @test NuriNetwork.cooling_tower_effectiveness(:cross, 1.3, 1e-12) ≈ 1 - exp(-1.3)
        @test NuriNetwork.cooling_tower_effectiveness(:counter, 1.3, 0.0) ≈ 1 - exp(-1.3)
    end

    @testset "야코비안 (차분 비교)" begin
        for component in (tower, CoolingTowerTLMA(; basin=false), CoolingTowerTLMA(; drift_fraction=0.01))
            z, x = cooling_tower_point(42.7)
            @test isempty(cooling_tower_jacobian_mismatches(component, z, x, COOLING_TOWER_AIR_INPUTS))
        end
    end

    @testset "회로망 정상 상태: 질량·에너지 보존" begin
        result = cooling_tower_network(tower, 42.7)
        outputs = result.outputs["net"][:, end]
        heat = outputs[1]
        evaporation = outputs[2]
        @test heat > 0
        @test evaporation > 0
        # 자동 보충: 수위가 처음 값 0.2 m 그대로다.
        @test outputs[4] ≈ 0.2 atol=1e-3
        # 수조 에너지 ṁ h(T_in) − Q_c + E h(T_makeup) = ṁ h(T_b) (보충수 = E)를 이분법으로 풀어
        # 그 T_b의 충전재 식이 회로망 출력과 같은지 본다.
        pressure = 101325.0
        humidity = NuriNetwork.moist_air_specific_humidity(air, pressure, 307.43, :wet_bulb_temperature, 298.71)
        density = pressure / (NuriNetwork.moist_air_gas_constant(air, humidity) * 307.43)
        state = (; pressure, temperature=307.43, humidity, dry_flow=30 * density * (1 - humidity), volumetric=30.0)
        function basin_balance(basin_K)
            fill = cooling_tower_fill(tower, 42.7, 308.15, basin_K, state)
            return 42.7 * liquid_enthalpy(308.15, pressure) - fill.heat_W +
                fill.evaporation_kg_s * liquid_enthalpy(288.15, pressure) - 42.7 * liquid_enthalpy(basin_K, pressure)
        end
        lower = 290.0
        upper = 308.0
        for _ in 1:80
            middle = (lower + upper) / 2
            if basin_balance(middle) > 0
                lower = middle
            else
                upper = middle
            end
        end
        steady = cooling_tower_fill(tower, 42.7, 308.15, (lower + upper) / 2, state)
        # 회로망의 B1 흐름 일은 p_B1/ρ (p_B1 ≈ p_air − 7 kPa, 동압)라 p_air로 쓴 이 식과 약 1e-5 다르다.
        @test heat ≈ steady.output_heat_W rtol=5e-5
        @test evaporation ≈ steady.evaporation_kg_s rtol=5e-5
        # 팬 일률: 명목 공기 부피 유량에서 P_N이다.
        @test outputs[3] ≈ 7500 * (30 / tower.nominal_air_volumetric_flow_m3_s)^3 rtol=1e-12
    end

    @testset "수조 없음, 역류" begin
        outputs = cooling_tower_network(CoolingTowerTLMA(; basin=false), 42.7).outputs["net"][:, end]
        @test outputs[1] > 0
        reverse = cooling_tower_network(tower, -42.7; t_end=100.0).outputs["net"][:, end]
        @test reverse[1] == 0
        @test reverse[2] == 0
        # 역류로 들어온 물은 수조에 쌓인다.
        @test reverse[4] > 0.2
    end

    @testset "케이스 파일" begin
        component = NuriNetwork.network_component_from_params(Dict{String, Any}("type" => "cooling_tower_tl_ma",
            "flow_arrangement" => "counter", "basin_area_m2" => 10.0))
        @test component isa CoolingTowerTLMA
        @test component.basin_area_m2 == 10.0
    end
end
