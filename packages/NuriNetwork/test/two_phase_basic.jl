# 2상 유체 기본 망 (작업 059g1)을 검증한다: IAPWS-IF97 시험값, 물 물성표, 밀도 미분표, 정규화 내부 에너지와 시작 에너지,
# 매개변수 검사, 부품 야코비안, 닫힌 체적실의 보존, Simscape 정적 기록 P1, 독립 기준해, 사례 파일.
# 부품 야코비안 도우미 gas_component_mismatches는 gas_basic.jl의 것을 쓴다.

using NuriODE: BDF, NDF
import NuriNetwork: if97_region1, if97_region2, if97_saturation_pressure, if97_saturation_temperature,
    two_phase_normalized_energy, two_phase_specific_volume, two_phase_temperature, two_phase_initial_energy,
    two_phase_energy_from_unorm, two_phase_density_slopes

include(joinpath(REPO, "benchmarks", "two_phase_basic_fixtures.jl"))
using .TwoPhaseBasicFixtures

function simulate_two_phase(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=TWO_PHASE_BASIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 풀어 시각과 출력 행렬 (행 = 출력, 열 = 시각)을 반환한다.
function two_phase_outputs(network; t_end=0.01, n_steps=2, rtol=1e-10, atol=1e-13)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_two_phase(system, BDF, t_end; n_steps, rtol, atol)
    return result.t, result.outputs["net"]
end

const TWO_PHASE_TP2_COMPONENTS = let
    text = read(joinpath(REPO, "examples", "system", "two_phase_basic.toml"), String)
    text[findfirst("[[block.component]]", text)[1]:(findfirst("[[connection]]", text)[1] - 1)]
end

function two_phase_case_text(components)
    return """
    [case]
    name = "two_phase_tp2"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-10
    absolute_tolerance = 1e-13
    t_end = 4.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 40.0
    bias = 340.0
    frequency_SI = 0.25
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"
    """
end

@testset "059g1. 2상 유체 기본 망" begin
    fluid = DEFAULT_TWO_PHASE_FLUID

    @testset "1. IAPWS-IF97 시험값" begin
        # IAPWS R7-97(2012) 표 5 (영역 1), 표 15 (영역 2), 표 35와 36 (포화선). 단위는 SI로 바꿨다.
        region1 = ((300.0, 3e6, 0.100215168e-2, 0.112324818e6, 0.392294792e3),
            (300.0, 80e6, 0.971180894e-3, 0.106448356e6, 0.368563852e3),
            (500.0, 3e6, 0.120241800e-2, 0.971934985e6, 0.258041912e4))
        for (T, p, v, u, s) in region1
            state = if97_region1(T, p)
            @test 1 / state.density_kg_m3 ≈ v rtol = 1e-8
            @test state.internal_energy_J_kg ≈ u rtol = 1e-8
            @test state.entropy_J_kgK ≈ s rtol = 1e-8
        end
        region2 = ((300.0, 3.5e3, 0.394913866e2, 0.241169160e7, 0.852238967e4),
            (700.0, 3.5e3, 0.923015898e2, 0.301262819e7, 0.101749996e5),
            (700.0, 30e6, 0.542946619e-2, 0.246861076e7, 0.517540298e4))
        for (T, p, v, u, s) in region2
            state = if97_region2(T, p)
            @test 1 / state.density_kg_m3 ≈ v rtol = 1e-8
            @test state.internal_energy_J_kg ≈ u rtol = 1e-8
            @test state.entropy_J_kgK ≈ s rtol = 1e-8
        end
        for (T, p) in ((300.0, 0.353658941e4), (500.0, 0.263889776e7), (600.0, 0.123443146e8))
            @test if97_saturation_pressure(T) ≈ p rtol = 1e-8
        end
        for (p, T) in ((0.1e6, 0.372755919e3), (1e6, 0.453035632e3), (10e6, 0.584149488e3))
            @test if97_saturation_temperature(p) ≈ T rtol = 1e-8
        end
    end

    @testset "2. 물 물성표" begin
        tables = water_two_phase_raw_tables()
        @test size(tables.specific_volume_liquid_m3_kg) == (25, 60)
        @test size(tables.specific_volume_vapor_m3_kg) == (25, 60)
        @test first(tables.pressures_Pa) ≈ 1e3 rtol = 1e-14
        @test last(tables.pressures_Pa) ≈ 15e6 rtol = 1e-14
        # 표의 포화 열 (ũ = 0, 1)은 포화 온도의 IF97 영역 1과 2의 값이다.
        for j in (1, 30, 60)
            p = tables.pressures_Pa[j]
            T_sat = if97_saturation_temperature(p)
            liquid = if97_region1(T_sat, p)
            vapor = if97_region2(T_sat, p)
            @test tables.saturated_liquid_energy_J_kg[j] ≈ liquid.internal_energy_J_kg rtol = 1e-10
            @test tables.saturated_vapor_energy_J_kg[j] ≈ vapor.internal_energy_J_kg rtol = 1e-10
            @test tables.temperature_liquid_K[end, j] ≈ T_sat rtol = 1e-10
            @test tables.temperature_vapor_K[1, j] ≈ T_sat rtol = 1e-10
            @test tables.specific_volume_liquid_m3_kg[end, j] ≈ 1 / liquid.density_kg_m3 rtol = 1e-10
            @test tables.specific_volume_vapor_m3_kg[1, j] ≈ 1 / vapor.density_kg_m3 rtol = 1e-10
        end
        # 액체 칸 i의 내부 에너지는 u_min + (ũ + 1)(u_sat,l − u_min)이다. 그 점의 IF97 상태와 표가 같다.
        j = 20
        p = tables.pressures_Pa[j]
        i = 12
        u = (tables.unorm_liquid[i] + 1) * tables.saturated_liquid_energy_J_kg[j]
        state = if97_region1(tables.temperature_liquid_K[i, j], p)
        @test state.internal_energy_J_kg ≈ u rtol = 1e-10
        @test 1 / state.density_kg_m3 ≈ tables.specific_volume_liquid_m3_kg[i, j] rtol = 1e-10
        @test state.entropy_J_kgK ≈ tables.entropy_liquid_J_kgK[i, j] rtol = 1e-10
        # 증기 칸: u = u_max + (ũ − 2)(u_max − u_sat,v).
        u = 3.6e6 + (tables.unorm_vapor[i] - 2) * (3.6e6 - tables.saturated_vapor_energy_J_kg[j])
        state = if97_region2(tables.temperature_vapor_K[i, j], p)
        @test state.internal_energy_J_kg ≈ u rtol = 1e-10
        @test 1 / state.density_kg_m3 ≈ tables.specific_volume_vapor_m3_kg[i, j] rtol = 1e-10
        # Prandtl 수 = ν c_p / (k v).
        @test tables.prandtl_vapor[i, j] ≈ tables.kinematic_viscosity_vapor_m2_s[i, j] * state.specific_heat_J_kgK /
            (tables.conductivity_vapor_W_mK[i, j] * tables.specific_volume_vapor_m3_kg[i, j]) rtol = 1e-10
    end

    @testset "3. 밀도 미분표" begin
        # 혼합물 영역: ρ = 1/v, v = v_l + ũ (v_g − v_l)이고 u = u_l + ũ (u_g − u_l)이다.
        # 그래서 ∂ρ/∂u|_p = −(v_g − v_l)/(v² (u_g − u_l))이다. 표 한가운데의 값을 이 식과 비교한다.
        j = 30
        p = fluid.pressures_Pa[j]
        unorm = 0.5
        u_liquid, u_vapor = NuriNetwork.two_phase_saturation_energies(fluid, p)
        v_liquid = two_phase_specific_volume(fluid, 0.0, p)
        v_vapor = two_phase_specific_volume(fluid, 1.0, p)
        v = v_liquid + unorm * (v_vapor - v_liquid)
        expected = -(v_vapor - v_liquid) / (v^2 * (u_vapor - u_liquid))
        pressure_slope, energy_slope = two_phase_density_slopes(fluid, unorm, p)
        @test energy_slope ≈ expected rtol = 2e-3
        @test pressure_slope > 0
        # MATLAB 함수 simscape.library.two_phase_fluid.densityDerivatives를 같은 물 표로 계산한 값 (압력 열 1:7:60).
        # 표 번호: 1~3 ∂ρ/∂u (액체, 증기, 혼합물), 4~6 ∂ρ/∂p. 액체 ∂ρ/∂p는 입력 반올림에 민감하다
        # (입력 1e-15 상대 섭동이 3e-8 상대 변화를 낳는다). 그래서 한계를 1e-7로 둔다.
        matlab_tables = (fluid.density_energy_liquid, fluid.density_energy_vapor, fluid.density_energy_mixture,
            fluid.density_pressure_liquid, fluid.density_pressure_vapor, fluid.density_pressure_mixture)
        worst = zeros(6)
        for line in readlines(joinpath(REPO, "benchmarks", "data", "two_phase_density_derivatives_matlab.csv"))[2:end]
            fields = split(line, ',')
            k = parse(Int, fields[1])
            i = parse(Int, fields[2])
            j = parse(Int, fields[3])
            value = parse(Float64, fields[4])
            scale = maximum(abs, matlab_tables[k][:, j])
            worst[k] = max(worst[k], abs(matlab_tables[k][i, j] - value) / scale)
        end
        @test worst[1] <= 1e-11
        @test worst[2] <= 1e-12
        @test worst[3] <= 1e-12
        @test worst[4] <= 1e-7
        @test worst[5] <= 1e-12
        @test worst[6] <= 1e-12
        # 전환 폭 (ũ 0~0.1, 0.9~1)의 섞기는 연속이다.
        for edge in (0.0, 0.1, 0.9, 1.0)
            low = two_phase_density_slopes(fluid, edge - 1e-9, p)
            high = two_phase_density_slopes(fluid, edge + 1e-9, p)
            @test low[1] ≈ high[1] rtol = 1e-6
            @test low[2] ≈ high[2] rtol = 1e-6
        end
    end

    @testset "3-1. 임계 압력을 넘는 표" begin
        # 마지막 압력 열을 임계 압력 위로 보고 액체와 증기의 경계를 하나로 합친 표.
        tables = water_two_phase_raw_tables()
        pressures_Pa = tables.pressures_Pa
        vapor_energy = copy(tables.saturated_vapor_energy_J_kg)
        vapor_energy[end] = tables.saturated_liquid_energy_J_kg[end]
        vapor_volume = copy(tables.specific_volume_vapor_m3_kg)
        vapor_volume[1, end] = tables.specific_volume_liquid_m3_kg[end, end]
        critical_pressure_Pa = (pressures_Pa[end-1] + pressures_Pa[end]) / 2
        supercritical = TwoPhaseFluid(; critical_pressure_Pa, saturated_vapor_energy_J_kg=vapor_energy,
            specific_volume_vapor_m3_kg=vapor_volume)
        p = pressures_Pa[end]
        @test supercritical.density_energy_mixture[1, end] ≈ supercritical.density_energy_liquid[end, end]
        @test supercritical.density_energy_mixture[end, end] ≈ supercritical.density_energy_vapor[1, end]
        for unorm in (-0.5, 0.5, 1.5)
            @test all(isfinite, two_phase_density_slopes(supercritical, unorm, p))
        end
        # 임계 압력 위에서는 경계를 지나도 비체적이 이어진다.
        boundary = vapor_energy[end]
        below, above = (NuriNetwork.two_phase_volume_at(supercritical, boundary + shift, p) for shift in (-1.0, 1.0))
        @test below ≈ above rtol = 1e-3
        # 경계가 둘이면 거부한다.
        @test_throws ArgumentError TwoPhaseFluid(; critical_pressure_Pa)
    end

    @testset "4. 정규화 내부 에너지와 시작 에너지" begin
        p = 2e5
        u_liquid, u_vapor = NuriNetwork.two_phase_saturation_energies(fluid, p)
        @test two_phase_normalized_energy(fluid, u_liquid, p)[1] ≈ 0 atol = 1e-14
        @test two_phase_normalized_energy(fluid, u_vapor, p)[1] ≈ 1 atol = 1e-14
        @test two_phase_normalized_energy(fluid, 0.0, p)[1] ≈ -1 atol = 1e-14
        @test two_phase_normalized_energy(fluid, 3.6e6, p)[1] ≈ 2 atol = 1e-14
        for unorm in (-0.7, 0.3, 1.4)
            u = two_phase_energy_from_unorm(fluid, unorm, p)
            @test two_phase_normalized_energy(fluid, u, p)[1] ≈ unorm rtol = 1e-12
        end
        # 건도와 기공률 지정.
        @test two_phase_initial_energy(fluid, p, :quality, 0.25) ≈ u_liquid + 0.25 * (u_vapor - u_liquid) rtol = 1e-14
        v_liquid = two_phase_specific_volume(fluid, 0.0, p)
        v_vapor = two_phase_specific_volume(fluid, 1.0, p)
        quality = 0.5 / v_vapor / (0.5 / v_liquid + 0.5 / v_vapor)
        @test two_phase_initial_energy(fluid, p, :void_fraction, 0.5) ≈ u_liquid + quality * (u_vapor - u_liquid) rtol = 1e-12
        # 온도 지정은 표의 T(ũ, p)를 거꾸로 읽는다. 다시 읽은 온도가 지정값이다.
        for T in (320.0, 450.0)
            u = two_phase_initial_energy(fluid, p, :temperature, T)
            unorm = two_phase_normalized_energy(fluid, u, p)[1]
            @test two_phase_temperature(fluid, unorm, p) ≈ T rtol = 1e-10
        end
        # 엔탈피 지정: h = u + p v.
        for h in (5e5, 2.9e6)
            u = two_phase_initial_energy(fluid, p, :enthalpy, h)
            unorm = two_phase_normalized_energy(fluid, u, p)[1]
            @test u + p * two_phase_specific_volume(fluid, unorm, p) ≈ h rtol = 1e-4
        end
        @test two_phase_initial_energy(fluid, p, :internal_energy, 7e5) == 7e5
    end

    @testset "5. 매개변수 검사" begin
        @test_throws ArgumentError Reservoir2P(; energy_spec=:density)
        @test_throws ArgumentError Reservoir2P(; pressure_spec=:gauge)
        @test_throws ArgumentError Reservoir2P(; reservoir_pressure_Pa=-1.0)
        @test_throws ArgumentError Reservoir2P(; area_m2=0.0)
        @test_throws ArgumentError FlowResistance2P(; nominal_pressure_drop_Pa=0.0)
        @test_throws ArgumentError FlowResistance2P(; nominal_specific_volume_m3_kg=-1.0)
        @test_throws ArgumentError LocalRestriction2P(; minimum_area_m2=1e-3, maximum_area_m2=1e-4)
        @test_throws ArgumentError LocalRestriction2P(; restriction_type=:open)
        @test_throws ArgumentError ConstantVolumeChamber2P(; port_count=5)
        @test_throws ArgumentError ConstantVolumeChamber2P(; volume_m3=0.0)
        @test_throws ArgumentError ConstantVolumeChamber2P(; time_constant_s=0.0)
        @test_throws ArgumentError ConstantVolumeChamber2P(; energy_spec=:quality, initial_quality=1.5)
        @test_throws ArgumentError ConstantVolumeChamber2P(; energy_spec=:void_fraction, initial_void_fraction=-0.1)
        @test_throws ArgumentError FlowRateSensor2P(; mass_flow=false, energy_flow=false)
        @test_throws ArgumentError PressureInternalEnergySensor2P(; pressure=false)
        @test_throws ArgumentError PressureInternalEnergySensor2P(; reference=:relative)
        @test_throws ArgumentError TwoPhaseFluidProperties2P(; unorm_liquid=[-1.0, -0.5, 0.1])
        @test_throws ArgumentError TwoPhaseFluidProperties2P(; minimum_internal_energy_J_kg=1e7)
        # 사용자 절점 이름은 2상 에너지 동반 절점의 접미사 "#U"로 끝날 수 없다.
        network = PhysicalNetwork()
        @test_throws ArgumentError add_component!(network, "cap", Cap2P(), "a#U")
    end

    @testset "5-1. 검사 체적 압력 손실 모델" begin
        # 액체에서는 비체적이 거의 일정하므로 ṁ = C_d S_R/(1 − r) √(2 ρ Δp)다 (r = S_R/S).
        network = PhysicalNetwork()
        add_component!(network, "inlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=5e5,
            reservoir_temperature_K=300), "a")
        add_component!(network, "flow", FlowRateSensor2P(), "a", "b")
        add_component!(network, "restriction", LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=2e-4,
            area_m2=1e-3, discharge_coefficient=0.7, pressure_loss_model=:control_volume), "b", "c")
        add_component!(network, "outlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=4e5,
            reservoir_temperature_K=300), "c")
        block = NetworkBlock(network)
        system = BlockSystem()
        add_block!(system, "net", block)
        mass_flow_kg_s = simulate(system, DormandPrince(); t_end=1.0, n_steps=1).outputs["net"][1, end]
        @test mass_flow_kg_s ≈ 0.7 * 2e-4 / (1 - 0.2) * sqrt(2 * 996.6 * 1e5) rtol = 2e-3
        @test_throws ArgumentError LocalRestriction2P(; pressure_loss_model=:orifice)
    end

    @testset "6. 부품 야코비안" begin
        # 두 포트 (p, u)×2. 내부 미지수 (ṁ, Φ_A, Φ_B, ht_I). 앞 방향과 뒤 방향, 액체–혼합물과 증기.
        forward = [5e5, 5e5, 2e5, 8e5]
        backward = [2e5, 8e5, 5e5, 5e5]
        vapor = [3e5, 2.7e6, 2e5, 2.65e6]
        for resistance in (FlowResistance2P(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.01, area_m2=1e-3),
                FlowResistance2P(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.005,
                    nominal_specific_volume_m3_kg=0.7, area_m2=1e-3))
            for (ports, flow) in ((forward, 0.01), (backward, -0.01), (vapor, 0.004))
                internals = [flow, flow * 6e5, -flow * 6e5, 6e5]
                @test isempty(gas_component_mismatches(resistance, ports, internals))
            end
        end
        restriction = LocalRestriction2P(; maximum_area_m2=2e-5, area_m2=1e-3)
        for (ports, flow) in ((forward, 0.01), (backward, -0.01), (vapor, 0.004))
            internals = [flow, flow * 6e5, -flow * 6e5, 6e5]
            @test isempty(gas_component_mismatches(restriction, ports, internals; inputs=[1.2e-5]))
        end
        control_volume = LocalRestriction2P(; maximum_area_m2=2e-4, area_m2=1e-3, pressure_loss_model=:control_volume)
        for (ports, flow, density) in ((forward, 0.01, 700.0), (backward, -0.01, 600.0), (vapor, 0.004, 1.4))
            internals = [flow, flow * 6e5, -flow * 6e5, 6e5, 1.001 * ports[2], 1.001 * ports[4], ports[2], density, 60.0]
            @test isempty(gas_component_mismatches(control_volume, ports, internals; inputs=[1.2e-4]))
        end
        # 저장조 (지정 압력, 과열), 두 방향.
        reservoir = Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=3e5, energy_spec=:superheating,
            reservoir_superheating_K=20.0, area_m2=1e-3)
        for flow in (2e-3, -2e-3)
            @test isempty(gas_component_mismatches(reservoir, [3e5, 2.6e6], [flow, flow * 2.7e6]))
        end
        # 2포트 체적실과 열 포트. 포트 (p, u)×2, T_H. 내부 미지수 포트마다 (ṁ, Φ), Q. 상태 (p, u, ρ_c).
        chamber = ConstantVolumeChamber2P(; volume_m3=1e-3, port_count=2, area_A_m2=1e-3, area_B_m2=8e-4)
        internals = [2e-3, 2e3, -1e-3, -1e3, 10.0]
        @test isempty(gas_component_mismatches(chamber, [2e5, 9e5, 2e5, 8e5, 400.0], internals;
            states=[2e5, 8.5e5, 3.0]))
        # 센서 (선형 통과 식과 표 읽기).
        @test isempty(gas_component_mismatches(FlowRateSensor2P(; volumetric_flow=true), [2e5, 9e5, 2e5, 9e5],
            [0.01, 9e3]))
    end

    @testset "7. 닫힌 체적실의 보존" begin
        # 막은 체적실 (2e5 Pa, 건도 0.3)에 Q = 500 W. 질량은 일정하고 m du/dt = Q다. 그래서 u_I = u₀ + Q t / m이다.
        # 막은 포트의 대류식 (ṁ = 0, Φ = 0)은 ht_in = ht_I다: 절점의 u_n + p v(u_n)이 u_I + p V/m과 같다.
        network = PhysicalNetwork()
        chamber = ConstantVolumeChamber2P(; volume_m3=1e-3, initial_pressure_Pa=2e5, energy_spec=:quality,
            initial_quality=0.3)
        add_component!(network, "chamber", chamber, "a", "h")
        add_component!(network, "cap", Cap2P(), "a")
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=500), "ground", "h")
        sensor = PressureInternalEnergySensor2P(; temperature=true, internal_energy=true)
        add_component!(network, "sensor", sensor, "a")
        t, outputs = two_phase_outputs(network; t_end=0.5, n_steps=5)
        u0 = two_phase_initial_energy(fluid, 2e5, :quality, 0.3)
        mass = 1e-3 / two_phase_specific_volume(fluid, 0.3, 2e5)
        for k in eachindex(t)
            p = outputs[1, k]
            u_node = outputs[3, k]
            node_volume = two_phase_specific_volume(fluid, two_phase_normalized_energy(fluid, u_node, p)[1], p)
            @test u_node + p * node_volume ≈ u0 + 500 * t[k] / mass + p * 1e-3 / mass rtol = 1e-9
        end
        # 혼합물이 데워지면 압력과 포화 온도가 오른다.
        @test outputs[1, end] > 2e5
        unorm = two_phase_normalized_energy(fluid, outputs[3, end], outputs[1, end])[1]
        @test 0 < unorm < 1
        @test outputs[2, end] ≈ two_phase_temperature(fluid, unorm, outputs[1, end]) rtol = 1e-9
        # 압력은 비체적이 V/m인 상태다 (보정 시간 상수 0.1 s의 지연만큼 다르다).
        @test two_phase_specific_volume(fluid, unorm, outputs[1, end]) ≈ 1e-3 / mass rtol = 1e-4
    end

    @testset "8. Simscape 정적 기록 P1" begin
        # simscape_two_phase_basic.m의 P1: 저장조 10개 (에너지 지정 7가지)와 막은 체적실 5개 (시작 지정 5가지)의
        # 온도와 내부 에너지. 같은 물성 표이므로 반올림 수준에서 같다.
        _, outputs = two_phase_outputs(two_phase_network_p1())
        record = two_phase_basic_record("P1")
        for i in axes(record.outputs, 1)
            @test outputs[i, end] ≈ record.outputs[i, end] rtol = 1e-11
        end
    end

    @testset "9. 독립 기준해" begin
        for name in TWO_PHASE_BASIC_MODELS
            system = build_two_phase_basic_system(name)
            reference = two_phase_basic_record(name; simscape=false)
            limits = getproperty(TWO_PHASE_BASIC_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(TWO_PHASE_BASIC_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_two_phase(system, method_type, t_end)
                @test two_phase_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "10. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "two_phase_basic.toml")
        expected = simulate_two_phase(build_two_phase_basic_system("TP2"), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "two_phase.toml")
            write(case_path, two_phase_case_text(TWO_PHASE_TP2_COMPONENTS))
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(TWO_PHASE_TP2_COMPONENTS, "volume = 2e-3" => "volume = 0.0")
            write(case_path, two_phase_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_spec = replace(TWO_PHASE_TP2_COMPONENTS, "energy_spec = \"void_fraction\"" =>
                "energy_spec = \"density\"")
            write(case_path, two_phase_case_text(invalid_spec))
            @test_throws ArgumentError run_case(load_case(case_path))

            # 물성 표를 사례 파일에서 바꾼다 (행의 배열). 기본 표와 같은 값이면 결과도 같다.
            tables = water_two_phase_raw_tables()
            rows(matrix) = "[" * join(["[" * join(repr.(matrix[i, :]), ", ") * "]" for i in axes(matrix, 1)], ", ") * "]"
            properties = """
            type = "two_phase_fluid_properties_2p"
            nodes = ["n0"]
            v_liq = $(rows(tables.specific_volume_liquid_m3_kg))
            q_rev = 0.01
            """
            custom = replace(TWO_PHASE_TP2_COMPONENTS,
                "type = \"two_phase_fluid_properties_2p\"\nnodes = [\"n0\"]\n" => properties)
            write(case_path, two_phase_case_text(custom))
            @test run_case(load_case(case_path)) == expected
        end
    end
end
