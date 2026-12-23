# 작업 506b 습공기 터보 기계의 시험: 습도 보정 식, 엔트로피 표 역풀이, 해석 야코비안, 회로망 정상 상태.
using NuriNetwork
using NuriSystem: BlockSystem, Constant, add_block!, connect!, simulate
using NuriODE: DormandPrince
using Test

# 해석 야코비안과 중앙 차분 야코비안이 다른 자리를 돌려준다 (절점 node_count개, 나머지는 내부 미지수).
function moist_air_machine_jacobian_mismatches(component, z, node_count)
    unknown_count = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):unknown_count, 1:0, 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, Float64[], Float64[], 0.0), nothing)
    residual = zeros(unknown_count)
    jacobian = zeros(unknown_count, unknown_count)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(unknown_count, unknown_count)
    scratch = zeros(unknown_count, unknown_count)
    for k in 1:unknown_count
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus = zeros(unknown_count)
        residual_minus = zeros(unknown_count)
        evaluate_at(setindex!(copy(z), z[k] + h, k), residual_plus, scratch)
        evaluate_at(setindex!(copy(z), z[k] - h, k), residual_minus, scratch)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

@testset "506b. 습공기 터보 기계" begin
    air = NuriNetwork.DEFAULT_MOIST_AIR

    @testset "1. 습도 보정과 엔트로피 표" begin
        # 건공기 기준 온도에서 θ = 1, 습공기는 (R_m / R_a)(γ_a / γ_m)배.
        @test NuriNetwork.moist_air_corrected_temperature_ratio(air, 288.15, 0.0, 288.15) ≈ 1 atol = 1e-15
        humidity = 0.02
        gas_ratio = NuriNetwork.moist_air_gas_constant(air, humidity) / air.dry_air_gas_constant_J_kgK
        heat_ratio = NuriNetwork.moist_air_heat_ratio(air, 288.15, 0.0) /
                     NuriNetwork.moist_air_heat_ratio(air, 330.0, humidity)
        @test NuriNetwork.moist_air_corrected_temperature_ratio(air, 330.0, humidity, 288.15) ≈
              330 / 288.15 * gas_ratio * heat_ratio rtol = 1e-14
        # 엔트로피 표 역풀이: φ_m(T_2) − φ_m(T_1) = Δφ.
        for (temperature, rise) in ((293.15, 120.0), (330.0, -80.0), (400.0, 300.0))
            outlet = NuriNetwork.moist_air_isentropic_temperature(air, temperature, humidity, rise)
            @test NuriNetwork.moist_air_entropy_integral(air, outlet, humidity) -
                  NuriNetwork.moist_air_entropy_integral(air, temperature, humidity) ≈ rise rtol = 1e-12
        end
        # 등엔트로피 용적형의 C: 공칭 습공기 (RH 0.5, 293.15 K)로 정한 값 (PC 탐침 0.030210).
        machine = PositiveDisplacementCompressorMA(; thermodynamic_model=:isentropic).machine
        @test machine.volumetric_coefficient ≈ 0.030210 atol = 1e-6
        # 건공기 공칭 (RH 0)도 받는다. 범위 밖 RH는 오류다.
        dry = PositiveDisplacementCompressorMA(; thermodynamic_model=:isentropic, nominal_inlet_relative_humidity=0)
        @test dry.machine.volumetric_coefficient > 0
        @test_throws ArgumentError PositiveDisplacementCompressorMA(; nominal_inlet_relative_humidity=1.5)
        # 다른 습공기 물성에 연결하면 C를 그 물성으로 다시 정한다 (같은 물성이면 같은 C).
        bound = NuriNetwork.with_domain_parameters(PositiveDisplacementCompressorMA(; thermodynamic_model=:isentropic),
            (air,))
        @test bound.machine.volumetric_coefficient == machine.volumetric_coefficient
        heavier = MoistAirProperties(; vapor_gas_constant_J_kgK=2 * air.vapor_gas_constant_J_kgK)
        rebound = NuriNetwork.with_domain_parameters(PositiveDisplacementCompressorMA(; thermodynamic_model=:isentropic),
            (heavier,))
        @test rebound.machine.volumetric_coefficient != machine.volumetric_coefficient
    end

    @testset "2. 해석 야코비안" begin
        enthalpy = NuriNetwork.moist_air_enthalpy(air, 288.0, 0.005)
        # 절점 (p_A, T_A, x_A, p_B, T_B, x_B, ω_R, ω_C), 내부 (ṁ, Φ_A, Φ_B, ṁ_w, ht_in, x_w,I, T_2).
        point(pressure_a, pressure_b, speed, mass_flow) = [pressure_a, 288.0, 0.005, pressure_b, 320.0, 0.006, speed,
            0.0, mass_flow, mass_flow * enthalpy, -mass_flow * (enthalpy + 3e4), mass_flow * 0.005, enthalpy, 0.0052,
            318.0]
        cases = ((CompressorMA(), point(101325.0, 500000.0, 1000.0, 20.0)),
            (TurbineMA(), point(200000.0, 101325.0, 1000.0, 60.0)),
            (FanMA(), point(101325.0, 106000.0, 300.0, 0.15)),
            (PositiveDisplacementCompressorMA(), point(101325.0, 300000.0, 100.0, 0.002)),
            (PositiveDisplacementCompressorMA(; thermodynamic_model=:isentropic), point(101325.0, 300000.0, 100.0, 0.002)))
        for (machine, z) in cases
            @test isempty(moist_air_machine_jacobian_mismatches(machine, z, 8))
        end
        # 이젝터: 절점 (A 셋, B 셋, S 셋), 내부 10개.
        ejector_enthalpy = NuriNetwork.moist_air_enthalpy(air, 293.0, 0.005)
        for outlet_pressure in (140000.0, 101325.0)
            z = [3e5, 293.0, 0.004, outlet_pressure, 293.5, 0.006, 101325.0, 292.5, 0.007, 0.069, 0.04, 95000.0,
                0.069 * ejector_enthalpy, -0.109 * ejector_enthalpy, 0.04 * ejector_enthalpy, ejector_enthalpy,
                0.069 * 0.004, 0.04 * 0.007, 0.0055]
            @test isempty(moist_air_machine_jacobian_mismatches(EjectorMA(), z, 9))
        end
    end

    @testset "3. 회로망 정상 상태" begin
        # 터빈: 저장조 A (0.2 MPa, 330 K, RH 0.5) → 터빈 → 저장조 B. 질량·수증기 보존, 축 일률 = −η_m ṁ w.
        network = PhysicalNetwork()
        reservoir(pressure, temperature) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
            temperature_spec=:specified, reservoir_temperature_K=temperature, humidity_value=0.5, area_m2=100.0)
        add_component!(network, "reservoir_a", reservoir(200000.0, 330.0), "supply")
        add_component!(network, "flow_a", FlowRateSensorMA(; vapor_flow=true), "supply", "a")
        add_component!(network, "turbine", TurbineMA(), "a", "b", "shaft", "ground")
        add_component!(network, "flow_b", FlowRateSensorMA(; vapor_flow=true), "b", "drain")
        add_component!(network, "reservoir_b", reservoir(101325.0, 288.15), "drain")
        add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
        add_component!(network, "torque", TorqueSensor(), "drive", "shaft")
        system = BlockSystem()
        add_block!(system, "speed", Constant(10000 * pi / 30))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("speed", 1), ("net", 1))
        result = simulate(system, DormandPrince(; relative_tolerance=1e-9, absolute_tolerance=1e-12); t_end=1e-3,
            n_steps=1)
        outputs = result.outputs["net"][:, end]
        @test outputs[1] > 0
        @test outputs[3] ≈ outputs[1] rtol = 1e-10
        @test outputs[4] ≈ outputs[2] rtol = 1e-10
        @test outputs[5] < 0
    end
end
