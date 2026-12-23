# 작업 507 Heat Exchanger Interface (G, TL), Specific Dissipation Heat Exchanger Interface (G, TL)를
# PC Simscape 탐침 (R2026a, 2026-12-23)과 비교한다. 원본은 보호된 .sscp라 블랙박스 탐침으로 식을 맞췄다.
# 기록: benchmarks/data/simscape_lib_fluid_systems_{hxi_g, sdhxi_g, hxi_tl, sdhxi_tl}.csv
# (손실 4방식 × 열전달 4방식, 정·역 흐름, 문턱 근처 작은 유량, 다른 압력·온도). 정상 상태 값이다.
# Simscape 회로: 저장조 A (in_pA, in_TA) → 인터페이스 → 유량원 (in_mdot, A → B 쪽으로 밀어냄) → 저장조 B (in_pB, in_TB),
# 열 포트 H에 열유량원 −in_Q_W. 저장조·유량원 면적 100 m² (포트 마디가 블록 안쪽 온도에 끌리지 않게).
# 열액체 기록은 Nuri 물 표 (IF97, 공기 0)를 Thermal Liquid Settings에 넣어 돌렸다.
# Nuri: 같은 회로를 노드 상태 (p_I, T_I)를 기록값에 두고 시작 시각의 대수 해로 푼다.
module HeatExchangerInterfaceBenchmark

using NuriNetwork
using NuriSystem
using Printf
using Test

const N = NuriNetwork

# 한계 (측정 최대를 괄호에 적고 올림). 보통 행은 |ṁ| > 1e-4 kg/s (TL 3e-4)다. 그보다 작은 행은 압력 차가
# 1e-5 Pa 꼴이라 기록 자릿수 (15자리, 2e5 Pa에서 2e-10 Pa)와 정상 상태 오차가 유량 오차를 정한다.
const GAS_FLOW_LIMIT = 1.5e-5          # C, HC, ṁ, M 상대 (3.2e-6, ṁ 2e-4 행)
const GAS_SMALL_FLOW_LIMIT = 5e-4      # (1.1e-4)
const GAS_TEMPERATURE_LIMIT_K = 2e-8   # T_H (4.8e-9)
const GAS_SMALL_TEMPERATURE_LIMIT_K = 1.5e-3   # (3.1e-4)
const LIQUID_FLOW_LIMIT = 4e-5         # (9.1e-6, ṁ ±1e-3 행)
const LIQUID_SMALL_FLOW_LIMIT = 1.5e-2 # (3.0e-3, ṁ = ±1e-5: 문턱 ṁ_th 1.3e-4보다 작아 정상 상태가 느리다)
const LIQUID_TEMPERATURE_LIMIT_K = 4e-10    # (7.9e-11)
const LIQUID_SMALL_TEMPERATURE_LIMIT_K = 4e-2   # (8.8e-3)
const PROPERTY_LIMIT = 5e-6            # CP 상대 (1.1e-6, ṁ −1e-3 행의 T_H를 따라감)
const HEAT_TABLE_LIMIT = 1e-13         # 낮은 Re 표 HC 상대 (4.6e-15)

const LOSS_SPECS = (:loss_coefficient, :haaland, :tabulated_darcy, :tabulated_euler)
const HEAT_SPECS = (:constant, :gnielinski, :tabulated_colburn, :tabulated_nusselt)

function csv_rows(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_$name.csv")
    header, lines... = readlines(path)
    keys = Symbol.(split(header, ','))
    return [NamedTuple{Tuple(keys)}(Tuple(parse.(Float64, split(line, ',')))) for line in lines if !isempty(line)]
end

# Simscape 기록에 쓴 물 표: water_thermal_liquid()의 액체 표와 같고 공기 비율만 0이다.
function air_free_water()
    temperatures_K = collect(273.16:10:373.16)
    pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
    shape = (length(temperatures_K), length(pressures_Pa))
    density = zeros(shape)
    bulk_modulus = zeros(shape)
    expansion = zeros(shape)
    internal_energy = zeros(shape)
    specific_heat = zeros(shape)
    kinematic_viscosity = zeros(shape)
    conductivity = zeros(shape)
    for j in eachindex(pressures_Pa)
        for i in eachindex(temperatures_K)
            state = N.if97_region1(temperatures_K[i], pressures_Pa[j])
            density[i, j] = state.density_kg_m3
            bulk_modulus[i, j] = 1 / state.compressibility_1_Pa
            expansion[i, j] = state.expansion_1_K
            internal_energy[i, j] = state.internal_energy_J_kg
            specific_heat[i, j] = state.specific_heat_J_kgK
            kinematic_viscosity[i, j] = N.water_viscosity(temperatures_K[i], state.density_kg_m3) / state.density_kg_m3
            conductivity[i, j] = N.water_conductivity(temperatures_K[i], pressures_Pa[j])
        end
    end
    return ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=density, bulk_modulus_Pa=bulk_modulus,
        expansion_1_K=expansion, internal_energy_J_kg=internal_energy, specific_heat_J_kgK=specific_heat,
        kinematic_viscosity_m2_s=kinematic_viscosity, conductivity_W_mK=conductivity, air_fraction=0)
end

const WATER = air_free_water()

# 출력: (ṁ_A, Φ_A, 인터페이스 출력 2개, ṁ_B, Φ_B, T_H).
function interface_outputs(component, row, gas)
    network = PhysicalNetwork()
    if gas
        add_component!(network, "a", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=1e6 * row.in_pA,
            reservoir_temperature_K=row.in_TA, area_m2=100), "sa")
        add_component!(network, "fa", FlowRateSensorG(), "sa", "pa")
        add_component!(network, "hx", component, "pa", "pb", "h")
        add_component!(network, "fb", FlowRateSensorG(), "m", "pb")
        add_component!(network, "src", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=row.in_mdot,
            area_A_m2=100, area_B_m2=100), "m", "sb")
        add_component!(network, "b", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=1e6 * row.in_pB,
            reservoir_temperature_K=row.in_TB, area_m2=100), "sb")
    else
        add_component!(network, "water", ThermalLiquidSettingsTL(WATER), "sa")
        add_component!(network, "a", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=1e6 * row.in_pA,
            reservoir_temperature_K=row.in_TA, area_m2=100), "sa")
        add_component!(network, "fa", FlowRateSensorTL(; mass_flow=true, energy_flow=true), "sa", "pa")
        add_component!(network, "hx", component, "pa", "pb", "h")
        add_component!(network, "fb", FlowRateSensorTL(; mass_flow=true, energy_flow=true), "m", "pb")
        add_component!(network, "src", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=row.in_mdot,
            area_m2=100), "m", "sb")
        add_component!(network, "b", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=1e6 * row.in_pB,
            reservoir_temperature_K=row.in_TB, area_m2=100), "sb")
    end
    add_component!(network, "q", HeatFlowRateSource(; heat_flow_W=-row.in_Q_W), "ground", "h")
    add_component!(network, "t", TemperatureSensor(), "h", "ground")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, NuriSystem.initial_state(block), Float64[], 0.0)
    return outputs
end

relative_error(value, reference) = abs(value - reference) / max(abs(reference), 1e-300)

# 한 CSV의 모든 행을 비교하고 (보통 행, 작은 유량 행)의 최대 오차를 찍는다.
function compare_rows(name, gas, dissipation, small_flow_kg_s, flow_limits, temperature_limits)
    worst_flow = [0.0, 0.0]
    worst_temperature = [0.0, 0.0]
    worst_property = [0.0, 0.0]
    for row in csv_rows(name)
        state = (; initial_pressure_Pa=1e6 * row.p_I, initial_temperature_K=row.T_I)
        if dissipation
            component = gas ? SpecificDissipationHeatExchangerInterfaceG(; state...) :
                        SpecificDissipationHeatExchangerInterfaceTL(; state...)
        else
            loss_spec = LOSS_SPECS[Int(row.pressure_loss_spec)]
            heat_spec = HEAT_SPECS[Int(row.heat_transfer_spec)]
            component = gas ? HeatExchangerInterfaceG(; loss_spec, heat_spec, state...) :
                        HeatExchangerInterfaceTL(; loss_spec, heat_spec, state...)
        end
        outputs = interface_outputs(component, row, gas)
        kind = abs(row.in_mdot) <= small_flow_kg_s ? 2 : 1
        if dissipation
            flow_error = max(relative_error(outputs[4], row.M), relative_error(-outputs[5], row.in_mdot))
            # 작은 유량 행의 c̄_p는 T_H 오차를 따라간다.
            property_error = relative_error(outputs[3], row.CP)
            worst_property[kind] = max(worst_property[kind], property_error)
            @test property_error <= (kind == 1 ? PROPERTY_LIMIT : flow_limits[2])
        else
            # C = ṁ_A c̄_p와 HC는 같은 ṁ_A를 쓴다.
            flow_error = max(relative_error(outputs[3], row.C), relative_error(outputs[4], row.HC),
                relative_error(-outputs[5], row.in_mdot))
        end
        temperature_error = abs(outputs[7] - row.H_T)
        worst_flow[kind] = max(worst_flow[kind], flow_error)
        worst_temperature[kind] = max(worst_temperature[kind], temperature_error)
        @test flow_error <= flow_limits[kind]
        @test temperature_error <= temperature_limits[kind]
    end
    @printf("HXI %s flow=%.3e small=%.3e T_H=%.3e small=%.3e CP=%.3e small=%.3e\n", name, worst_flow[1],
        worst_flow[2], worst_temperature[1], worst_temperature[2], worst_property[1], worst_property[2])
    return nothing
end

@testset "507. 열교환기 인터페이스 Simscape 탐침" begin
    gas_flow = (GAS_FLOW_LIMIT, GAS_SMALL_FLOW_LIMIT)
    gas_temperature = (GAS_TEMPERATURE_LIMIT_K, GAS_SMALL_TEMPERATURE_LIMIT_K)
    liquid_flow = (LIQUID_FLOW_LIMIT, LIQUID_SMALL_FLOW_LIMIT)
    liquid_temperature = (LIQUID_TEMPERATURE_LIMIT_K, LIQUID_SMALL_TEMPERATURE_LIMIT_K)
    @testset "표 열전달 낮은 Re (G, Re 5~1500)" begin
        # hxi_g_low_re: 같은 회로, 손실 계수, Q 500 W. 기체 물성은 상수라 HC는 ṁ만의 함수다.
        worst = 0.0
        for row in csv_rows("hxi_g_low_re")
            model = heat_exchanger_flow_model(; heat_spec=HEAT_SPECS[Int(row.heat_transfer_spec)])
            gas = N.DEFAULT_GAS
            viscosity = N.gas_dynamic_viscosity(gas)
            conductivity = N.gas_conductivity(gas)
            prandtl = N.gas_specific_heat(gas) * viscosity / conductivity
            error = relative_error(heat_exchanger_heat_coefficient(model, row.in_mdot, viscosity, conductivity, prandtl),
                row.HC)
            worst = max(worst, error)
            @test error <= HEAT_TABLE_LIMIT
        end
        @printf("HXI low_re HC=%.3e\n", worst)
    end
    @testset "Heat Exchanger Interface (G)" begin
        compare_rows("hxi_g", true, false, 1e-4, gas_flow, gas_temperature)
    end
    @testset "Specific Dissipation Heat Exchanger Interface (G)" begin
        compare_rows("sdhxi_g", true, true, 1e-4, gas_flow, gas_temperature)
    end
    @testset "Heat Exchanger Interface (TL)" begin
        compare_rows("hxi_tl", false, false, 3e-4, liquid_flow, liquid_temperature)
    end
    @testset "Specific Dissipation Heat Exchanger Interface (TL)" begin
        compare_rows("sdhxi_tl", false, true, 3e-4, liquid_flow, liquid_temperature)
    end
end

end
