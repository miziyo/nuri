# 작업 505b 미리 정한 유체 물성 블록 (IL, TL, 2P)의 표와 회로 전파를 검증한다.

# 포화 상태 기준값: CoolProp 8.1.0 (HEOS) PropsSI, p ≈ 0.3 p_crit (표 격자점이 아님).
# (p [Pa], T_sat [K], u_sat,l [J/kg], u_sat,v [J/kg]).
const PREDEFINED_SATURATION_REFERENCE = (
    ammonia=(3.41e6, 344.417534, 691062.637, 1503908.14),
    carbon_dioxide=(2.21e6, 256.943109, 160508.31, 398643.291),
    isobutane=(1.09e6, 343.253956, 374221.515, 607560.208),
    propane=(1.28e6, 310.251725, 296106.435, 566192.551),
    r1233zde=(1.07e6, 374.279132, 325830.336, 450086.476),
    r1234yf=(1.02e6, 313.209082, 254147.731, 369857.906),
    r134a=(1.22e6, 320.108268, 265839.58, 402258.82),
    r22=(1.5e6, 312.24503, 247121.998, 392888.438),
    r32=(1.73e6, 299.034584, 245495.605, 480790.53),
    r404a=(1.12e6, 293.907818, 228822.66, 355982.191),
    r407c=(1.39e6, 304.018075, 244543.204, 400632.078),
    r410a=(1.47e6, 293.712568, 231082.369, 400555.577))

# 저장조 (1 MPa, 330 K) → 유량 센서 → 유동 저항 → 저장조 (0.9 MPa)에서 마지막 시각의 출력 (ṁ, V̇, T_A)이다.
function predefined_two_phase_outputs(fluid)
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidPredefinedProperties2P(; fluid), "a")
    add_component!(network, "inlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=1e6,
        energy_spec=:temperature, reservoir_temperature_K=330.0), "a")
    add_component!(network, "flow", FlowRateSensor2P(; volumetric_flow=true, energy_flow=false), "a", "b")
    add_component!(network, "resistance", FlowResistance2P(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.1),
        "b", "c")
    add_component!(network, "outlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=0.9e6,
        energy_spec=:temperature, reservoir_temperature_K=330.0), "c")
    add_component!(network, "sensor", PressureInternalEnergySensor2P(; pressure=false, temperature=true), "a")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.01, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "505b. 미리 정한 유체 물성" begin
    @testset "1. 2상 냉매 표 = CoolProp 포화 상태 (격자 사이)" begin
        for (name, (p, temperature, liquid_energy, vapor_energy)) in pairs(PREDEFINED_SATURATION_REFERENCE)
            fluid = two_phase_predefined_fluid(name)
            liquid, vapor = NuriNetwork.two_phase_saturation_energies(fluid, p)
            # 압력 60개 로그 격자의 선형 보간 오차 (측정 최대 0.094 K).
            @test isapprox(NuriNetwork.two_phase_temperature(fluid, 0.0, p), temperature; atol=0.2)
            @test isapprox(liquid, liquid_energy; rtol=2e-3)
            @test isapprox(vapor, vapor_energy; rtol=2e-3)
        end
        @test_throws ArgumentError two_phase_predefined_fluid(:r454b)
        # 이산화 탄소의 대기압은 표의 최소 압력으로 옮겨진다.
        carbon_dioxide = two_phase_predefined_fluid(:carbon_dioxide)
        @test carbon_dioxide.atmospheric_pressure_Pa == first(carbon_dioxide.pressures_Pa)
        # 물은 기본 2상 물성과 같다.
        @test two_phase_predefined_fluid(:water).temperature_K == NuriNetwork.DEFAULT_TWO_PHASE_FLUID.temperature_K
    end

    @testset "2. 물 (IL, TL) = IAPWS" begin
        il = IsothermalLiquidPredefinedPropertiesIL(; temperature_K=293.15).fluid
        # IAPWS-95 (NIST 웹북) 293.15 K, 0.101325 MPa: ρ 998.21 kg/m³, μ 1.0016e-3 Pa·s.
        @test isapprox(il.density_kg_m3, 998.21; rtol=1e-4)
        @test isapprox(il.kinematic_viscosity_m2_s * il.density_kg_m3, 1.0016e-3; rtol=1e-3)
        @test isapprox(il.bulk_modulus_Pa, 2.18e9; rtol=5e-3)
        @test_throws ArgumentError IsothermalLiquidPredefinedPropertiesIL(; temperature_K=400)
        @test_throws ArgumentError IsothermalLiquidPredefinedPropertiesIL(; fluid=:diesel)
        tl = ThermalLiquidPropertiesTL().fluid
        @test tl.density_kg_m3 == NuriNetwork.DEFAULT_THERMAL_LIQUID.density_kg_m3
        @test ThermalLiquidPropertiesTL(; atmospheric_pressure_Pa=2e5).fluid.atmospheric_pressure_Pa == 2e5
        @test_throws ArgumentError ThermalLiquidPropertiesTL(; fluid=:glycerol)
    end

    @testset "3. 회로에 물성이 전파된다 (R134a)" begin
        outputs = predefined_two_phase_outputs(:r134a)
        water = predefined_two_phase_outputs(:water)
        # 330 K 저장조 상태가 절점 온도로 보인다. 질량 유량은 밀도와 무관한 저항 법칙이라 같고,
        # 부피 유량은 유체의 비체적 (R134a 과열 증기 ≫ 물 액체)을 따른다.
        @test isapprox(outputs[3], 330.0; atol=1e-6)
        @test isapprox(outputs[1], water[1]; rtol=1e-12)
        @test outputs[2] > 10 * water[2]
    end
end
