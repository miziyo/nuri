# 작업 509 접합부 (T, Y, Cross의 IL, TL, MA)의 매개변수, 모드 판정, 야코비안, 정상 압력차, 에너지 보존을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "fluid_junctions_fixtures.jl"))
using .FluidJunctionsFixtures

# 해석 야코비안과 중심 차분 야코비안의 어긋난 항목. z = (p_A, p_B, p_C, ṁ_A, ṁ_B, ṁ_C, p_I), x = (K_A, K_B, K_C).
# 열액체는 z = (6개 포트 절점, 11개 내부 미지수)다.
function junction_jacobian_mismatches(component, z, x)
    node_count = length(NuriNetwork.port_domains(component))
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):length(z), 1:length(x), 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, x, Float64[], 0.0), 0)
    N = length(z)
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate_at(setindex!(copy(z), z[k] + h, k), residual_plus, scratch)
        evaluate_at(setindex!(copy(z), z[k] - h, k), residual_minus, scratch)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

function junction_steady_drops(junction, flow_a, flow_b)
    system = build_junction_system(junction, flow_a, flow_b)
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "509. T-Junction (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError TJunctionIL(; area_main_m2=0)
        @test_throws ArgumentError TJunctionIL(; area_branch_m2=-1)
        @test_throws ArgumentError TJunctionIL(; loss_model=:idelchik)
        @test_throws ArgumentError TJunctionIL(; loss_model=:custom, main_converging_loss=-0.1)
        @test_throws ArgumentError TJunctionIL(; loss_model=:constant, loss_coefficient_c=0)
        @test_throws ArgumentError TJunctionIL(; time_constant_s=0)
        @test_throws ArgumentError TJunctionIL(; initial_configuration=:colliding)
        junction = TJunctionIL()
        @test NuriNetwork.port_domains(junction) == (NuriNetwork.IsothermalLiquid, NuriNetwork.IsothermalLiquid,
            NuriNetwork.IsothermalLiquid)
        @test NuriNetwork.component_states(junction) == 3
        @test NuriNetwork.component_states(TJunctionIL(; loss_model=:constant)) == 0
        # Crane: 20 f_T(d_main), 60 f_T(d_side) (Simscape 탐침 0.3299, 1.083).
        crane = junction_probe_component(:crane)
        @test crane.main_diverging_loss ≈ 0.32972966663235903 rtol = 1e-12
        @test crane.branch_converging_loss ≈ 1.0830267609437043 rtol = 1e-12
        # 처음 모드를 주면 그 모드의 K에서 시작한다.
        custom = TJunctionIL(; loss_model=:custom, JUNCTION_CUSTOM_LOSSES..., initial_configuration=:converging_to_c)
        @test NuriNetwork.initial_mode(custom) == 5
        @test NuriNetwork.initial_states(custom) ≈ [0.9, 0.9, 0.0]
        @test NuriNetwork.initial_states(junction_probe_component(:custom)) == [1.0, 1.0, 1.0]
    end

    @testset "2. 모드 판정" begin
        threshold = 1e-3
        @test NuriNetwork.junction_flow_mode((1.0, -0.4, -0.6), threshold, 0) == 1
        @test NuriNetwork.junction_flow_mode((-1.0, 0.4, 0.6), threshold, 0) == 3
        @test NuriNetwork.junction_flow_mode((0.5, 0.5, -1.0), threshold, 0) == 5
        @test NuriNetwork.junction_flow_mode((-0.5, -0.5, 1.0), threshold, 0) == 6
        # 문턱 안 유량이 있으면 앞 모드를 유지한다.
        @test NuriNetwork.junction_flow_mode((1.0, -1.0, 1e-4), threshold, 4) == 4
        @test NuriNetwork.junction_flow_mode((0.0, 0.0, 0.0), threshold, 0) == 0
    end

    @testset "3. 야코비안" begin
        z = [1.2e5, 1.1e5, 1.0e5, 0.6, -0.25, -0.35, 1.15e5]
        for model in (:custom, :constant)
            junction = junction_probe_component(model)
            x = model === :custom ? [0.3, 0.7, 1.9] : Float64[]
            @test isempty(junction_jacobian_mismatches(junction, z, x))
        end
        # 문턱 근처 작은 유량.
        z_small = [101325.01, 101325.0, 101325.0, 2e-3, -5e-4, -1.5e-3, 101325.005]
        @test isempty(junction_jacobian_mismatches(junction_probe_component(:custom), z_small, [0.5, 0.7, 1.3]))
    end

    @testset "4. 정상 압력차와 독립 기준해" begin
        cases = (("DivergingFromA", 0.8, -0.5), ("ConvergingToB", 0.3, -0.9), ("ConvergingToC", 0.4, 0.2),
            ("DivergingFromC", -0.005, -0.003))
        for model in (:custom, :crane)
            junction = junction_probe_component(model)
            for (mode, flow_a, flow_b) in cases
                drops = junction_steady_drops(junction, flow_a, flow_b)
                reference = junction_reference_drops(model, mode, (flow_a, flow_b, -flow_a - flow_b))
                @test maximum(abs.(drops .- reference)) <= 2e-8 * maximum(abs.(reference))
            end
        end
    end
end

# 열액체 회로: A (320 K), B (300 K) 저장조에서 유량원으로 들어가고 C (310 K) 저장조로 나간다.
# 출력: A, B, C 유량 센서 (ṁ, Φ)와 p_A − p_C.
function junction_tl_outputs(junction, flow_a, flow_b)
    network = PhysicalNetwork()
    supply = (pressure_spec=:specified, reservoir_pressure_Pa=2e5, area_m2=100.0)
    add_component!(network, "reservoir_a", ReservoirTL(; supply..., reservoir_temperature_K=320.0), "a0")
    add_component!(network, "source_a", FlowRateSourceTL(; area_m2=0.01), "a0", "a1")
    add_component!(network, "sensor_a", FlowRateSensorTL(), "a1", "a")
    add_component!(network, "reservoir_b", ReservoirTL(; supply..., reservoir_temperature_K=300.0), "b0")
    add_component!(network, "source_b", FlowRateSourceTL(; area_m2=0.01), "b0", "b1")
    add_component!(network, "sensor_b", FlowRateSensorTL(), "b1", "b")
    add_component!(network, "junction", junction, "a", "b", "c")
    add_component!(network, "sensor_c", FlowRateSensorTL(), "c", "c1")
    add_component!(network, "reservoir_c", ReservoirTL(; supply..., reservoir_temperature_K=310.0), "c1")
    add_component!(network, "pressure", PressureTemperatureSensorTL(; reference=:difference), "a", "c")
    system = BlockSystem()
    add_block!(system, "u1", NuriSystem.Constant(flow_a))
    add_block!(system, "u2", NuriSystem.Constant(flow_b))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "509b. T-Junction (TL)" begin
    @testset "1. 포트와 야코비안" begin
        junction = TJunctionTL(; area_main_m2=0.01, area_branch_m2=0.004, loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        @test length(NuriNetwork.port_domains(junction)) == 6
        @test NuriNetwork.component_internals(junction) == 11
        @test NuriNetwork.component_states(junction) == 3
        liquid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        energy = NuriNetwork.tl_internal_energy(liquid, 310.0, 2e5).value
        z = [2.02e5, 320.0, 2.01e5, 300.0, 2.0e5, 310.0, 0.6, 0.3, -0.9, 2.005e5, 8e4, 3e4, -1.1e5, energy,
            320.0, 300.0, 312.0]
        for model in (:custom, :constant)
            component = NuriNetwork.with_domain_parameters(TJunctionTL(; area_main_m2=0.01, area_branch_m2=0.004,
                loss_model=model, JUNCTION_CUSTOM_LOSSES..., JUNCTION_CONSTANT_LOSSES...),
                (liquid, liquid, liquid, liquid, liquid, liquid))
            x = model === :custom ? [0.9, 0.9, 0.0] : Float64[]
            @test isempty(junction_jacobian_mismatches(component, z, x))
        end
    end

    @testset "2. 혼합과 에너지 보존" begin
        for model in (:custom, :crane, :constant)
            junction = TJunctionTL(; area_main_m2=0.01, area_branch_m2=0.004, loss_model=model,
                JUNCTION_CUSTOM_LOSSES..., JUNCTION_CONSTANT_LOSSES...)
            # C로 모임: A 0.6 kg/s (320 K), B 0.3 kg/s (300 K).
            outputs = junction_tl_outputs(junction, 0.6, 0.3)
            flow_a, energy_a, flow_b, energy_b, flow_c, energy_c = outputs[1:6]
            @test flow_c ≈ flow_a + flow_b rtol = 1e-12
            @test energy_c ≈ energy_a + energy_b rtol = 1e-9
            @test outputs[7] > 0
        end
    end
end

# 습공기 회로: A (320 K, x_w 0.01), B (300 K, 0.005) 저장조에서 유량원으로 들어가고 C (310 K, 0.008) 저장조로 나간다.
# 출력: A, B, C 유량 센서 (ṁ, Φ, ṁ_w)와 p_A − p_C.
function junction_ma_outputs(junction, flow_a, flow_b)
    network = PhysicalNetwork()
    reservoir(temperature_K, humidity) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
        temperature_spec=:specified, reservoir_temperature_K=temperature_K, humidity_spec=:specific_humidity,
        humidity_value=humidity, area_m2=100.0)
    sensor() = FlowRateSensorMA(; energy_flow=true, vapor_flow=true)
    add_component!(network, "reservoir_a", reservoir(320.0, 0.01), "a0")
    add_component!(network, "source_a", FlowRateSourceMA(), "a0", "a1")
    add_component!(network, "sensor_a", sensor(), "a1", "a")
    add_component!(network, "reservoir_b", reservoir(300.0, 0.005), "b0")
    add_component!(network, "source_b", FlowRateSourceMA(), "b0", "b1")
    add_component!(network, "sensor_b", sensor(), "b1", "b")
    add_component!(network, "junction", junction, "a", "b", "c")
    add_component!(network, "sensor_c", sensor(), "c", "c1")
    add_component!(network, "reservoir_c", reservoir(310.0, 0.008), "c1")
    add_component!(network, "pressure", PressureTemperatureSensorMA(; reference=:difference), "a", "c")
    system = BlockSystem()
    add_block!(system, "u1", NuriSystem.Constant(flow_a))
    add_block!(system, "u2", NuriSystem.Constant(flow_b))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "509b. T-Junction (MA)" begin
    @testset "1. 포트와 야코비안" begin
        @test_throws ArgumentError TJunctionMA(; laminar_pressure_ratio=1)
        @test_throws ArgumentError TJunctionMA(; zero_flow_pressure_ratio=0)
        junction = TJunctionMA(; area_main_m2=0.01, area_branch_m2=0.004, loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        @test length(NuriNetwork.port_domains(junction)) == 9
        @test NuriNetwork.component_internals(junction) == 12
        @test NuriNetwork.component_states(junction) == 3
        air = NuriNetwork.DEFAULT_MOIST_AIR
        z = [2.02e5, 320.0, 0.01, 2.01e5, 300.0, 0.005, 2.0e5, 310.0, 0.008, 0.06, 0.03, -0.09, 2.005e5,
            2e4, 9e3, -2.9e4, 6e-4, 1.5e-4, -7.5e-4, 312.0, 0.0083]
        for model in (:custom, :constant)
            component = NuriNetwork.with_domain_parameters(TJunctionMA(; area_main_m2=0.01, area_branch_m2=0.004,
                loss_model=model, JUNCTION_CUSTOM_LOSSES..., JUNCTION_CONSTANT_LOSSES...), ntuple(_ -> air, 9))
            x = model === :custom ? [0.9, 0.9, 0.0] : Float64[]
            @test isempty(junction_jacobian_mismatches(component, z, x))
        end
    end

    @testset "2. 혼합과 보존" begin
        for model in (:custom, :crane, :constant)
            junction = TJunctionMA(; area_main_m2=0.01, area_branch_m2=0.004, loss_model=model,
                JUNCTION_CUSTOM_LOSSES..., JUNCTION_CONSTANT_LOSSES...)
            # C로 모임: A 0.06 kg/s, B 0.03 kg/s.
            outputs = junction_ma_outputs(junction, 0.06, 0.03)
            flow_a, energy_a, vapor_a, flow_b, energy_b, vapor_b, flow_c, energy_c, vapor_c = outputs[1:9]
            @test flow_c ≈ flow_a + flow_b rtol = 1e-10
            @test energy_c ≈ energy_a + energy_b rtol = 1e-8
            @test vapor_c ≈ vapor_a + vapor_b rtol = 1e-8
            # 섞인 비습도 = 질량 가중 평균.
            @test vapor_c / flow_c ≈ (0.06 * 0.01 + 0.03 * 0.005) / 0.09 rtol = 1e-4
            @test outputs[10] > 0
        end
    end

    @testset "3. 포트 정온도와 단면적 가중 밀도" begin
        air = NuriNetwork.DEFAULT_MOIST_AIR
        # 표의 안쪽, 꺾이는 곳, 양 끝의 선형 외삽에서 전엔탈피를 다시 정온도로 바꾼다.
        temperatures = (air.temperatures_K[1] - 0.5, 310.75, air.temperatures_K[12], air.temperatures_K[end] + 0.5)
        for temperature in temperatures
            for factor in (0.0, 0.012, 0.13)
                total = NuriNetwork.moist_air_enthalpy(air, temperature, 0.007) + factor * temperature^2
                recovered = NuriNetwork.junction_static_temperature(air, 0.007, total, factor)
                @test recovered ≈ temperature rtol = 1e-13
            end
        end

        # 희소 조립에서 쓰는 비물리적 탐색점에도 밀도는 유한해야 한다.
        probe = NuriNetwork.junction_static_temperature(air, 0.925, -5.04e5, 8.49e9)
        @test isfinite(probe)
        @test probe > 0

        # 비습도는 포트마다 다르다. 기준 온도는 각 포트의 전엔탈피 잔차를 이분법으로 풀어 구한다.
        areas = (0.01, 0.01, 0.004)
        pressures = (2.14e5, 2.09e5, 2.0e5)
        humidities = (0.01, 0.005, 0.008)
        flows = (0.89, -0.21, -0.68)
        humidity = 0.009
        total = NuriNetwork.moist_air_enthalpy(air, 317.5, humidity)
        gas_constant = NuriNetwork.moist_air_gas_constant(air, humidity)
        densities = ntuple(3) do port
            lo = 250.0
            hi = 370.0
            for i in 1:60
                temperature = (lo + hi) / 2
                density = pressures[port] / (gas_constant * temperature)
                speed = flows[port] / (areas[port] * density)
                enthalpy = NuriNetwork.moist_air_enthalpy(air, temperature, humidities[port])
                if enthalpy + speed^2 / 2 < total
                    lo = temperature
                else
                    hi = temperature
                end
            end
            return pressures[port] / (gas_constant * (lo + hi) / 2)
        end
        pressure, density = NuriNetwork.junction_moist_air_state(air, areas, pressures,
            humidities, flows, total, humidity)
        @test pressure == sum(pressures) / 3
        @test density ≈ sum(areas .* densities) / sum(areas) rtol = 1e-13
        reverse_flows = map(-, flows)
        _, reverse_density = NuriNetwork.junction_moist_air_state(air, areas, pressures,
            humidities, reverse_flows, total, humidity)
        @test reverse_density == density

        # 질량 유량과 비습도가 압력 손실에 주는 영향도 중심차분과 비교한다.
        junction = TJunctionMA(; area_main_m2=0.01, area_branch_m2=0.004, loss_model=:custom,
            JUNCTION_CUSTOM_LOSSES...)
        z = [2.14e5, 320.0, 0.01, 2.09e5, 300.0, 0.005, 2.0e5, 310.0, 0.008,
            0.89, -0.21, -0.68, 2.13e5, 4e4, -9e3, -3.1e4, 0.0089, -0.0021, -0.0068, 317.5, 0.009]
        @test isempty(junction_jacobian_mismatches(junction, z, [0.0, 0.7, 1.9]))
    end

    @testset "4. 습공기 Y형의 사용자 지정 손실" begin
        # Y형이 허용하는 초기 모드는 B 공통 두 가지다. 작동 중에는 여섯 방향이 모두 생긴다.
        for mode in NuriNetwork.JUNCTION_MODE_NAMES
            params = (; initial_configuration=mode, loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
            tee = TJunctionMA(; area_branch_m2=0.004, params...)
            if mode == :diverging_from_b || mode == :converging_to_b
                branch = YJunctionMA(; params...)
                @test NuriNetwork.initial_states(branch) == NuriNetwork.initial_states(tee)
            else
                @test_throws ArgumentError YJunctionMA(; params...)
            end
            active = YJunctionMA(; loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
            law = NuriNetwork.moist_air_junction_loss_law(active)
            mode_index = NuriNetwork.initial_mode(tee)
            target = NuriNetwork.junction_target_losses(law, mode_index)
            @test collect(target) == NuriNetwork.initial_states(tee)
        end
        normal = YJunctionMA()
        @test NuriNetwork.moist_air_junction_loss_law(normal) === normal.law

        # 초기 모드와 실제 모드가 달라도 A에서 나뉠 때 두 관의 압력 손실이 같아야 한다.
        tee = TJunctionMA(; area_branch_m2=0.004, loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        branch = YJunctionMA(; loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        function outlet_state(junction)
            system = build_junction_system_ma(junction, (320.0, 300.0, 310.0), (0.01, 0.005, 0.008), 0.35, -0.2555)
            method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
            result = simulate(system, method; t_end=0.05, n_steps=2)
            return result.outputs["net"][:, end]
        end
        @test outlet_state(branch) ≈ outlet_state(tee) rtol = 1e-11
    end
end

@testset "509c. Y-Junction (IL)" begin
    @testset "1. 매개변수와 목표 계수" begin
        @test_throws ArgumentError YJunctionIL(; angle_deg=90)
        @test_throws ArgumentError YJunctionIL(; loss_model=:crane)
        @test_throws ArgumentError YJunctionIL(; saturation_ratio=0.5)
        @test_throws ArgumentError YJunctionIL(; smoothing_factor=1)
        @test_throws ArgumentError YJunctionIL(; initial_configuration=:converging_to_c)
        junction = YJunctionIL()
        @test NuriNetwork.component_states(junction) == 3
        @test NuriNetwork.initial_states(junction) == [1.0, 1.0, 1.0]
        # 비 0.5 (늘여도 0.5), α = 45°, a = 2.5: 모임 주관 [1 − 0.25 − 2 cos45 · 2.5 · 0.25]/0.25.
        converging = NuriNetwork.y_junction_target_losses(junction, 4, 0.5, 0.5)
        @test converging[1] ≈ (0.75 - 2 * cosd(45) * 2.5 * 0.25) / 0.25 rtol = 1e-12
        @test converging[3] ≈ (1 + 1.25^2 - 0.5 - 2 * cosd(45) * 2.5 * 0.25) / 1.25^2 rtol = 1e-12
        diverging = NuriNetwork.y_junction_target_losses(junction, 2, 0.5, 0.5)
        @test diverging[1] ≈ 0.4 rtol = 1e-12
        @test diverging[2] == 0
        # 비 0.1은 0.2로 잘린다. 비 0.7은 0.5 + 0.2/0.995로 늘인다.
        @test NuriNetwork.y_junction_target_losses(junction, 4, 0.1, 0.9) ==
              NuriNetwork.y_junction_target_losses(junction, 4, 0.2, 0.8)
        @test NuriNetwork.y_junction_saturated_ratio(junction, 0.7) ≈ 0.5 + 0.2 / 0.995 rtol = 1e-14
        # 유효하지 않은 모드.
        @test NuriNetwork.y_junction_target_losses(junction, 1, 0.5, 0.5) == (0.0, 1.0, 1.0)
        @test NuriNetwork.y_junction_target_losses(junction, 5, 0.5, 0.5) == (1.0, 1.0, 0.0)
        custom = YJunctionIL(; loss_model=:custom, JUNCTION_CUSTOM_LOSSES...)
        @test NuriNetwork.y_junction_target_losses(custom, 4, 0.3, 0.7) == (0.5, 0.0, 1.3)
    end

    @testset "2. 정상 압력차" begin
        # B로 모임: A 0.6, C 0.4 kg/s. 정상에서 K = 목표 계수이므로 Δp를 식으로 다시 계산한다.
        junction = YJunctionIL()
        drops = junction_steady_drops(junction, 0.6, -1.0)
        ratio = NuriNetwork.y_junction_saturated_ratio(junction, 0.4)
        main_loss = (1 - (1 - ratio)^2 - 2 * cosd(45) * 2.5 * ratio^2) / (1 - ratio)^2
        side_loss = (1 + (2.5ratio)^2 - 2 * (1 - ratio)^2 - 2 * cosd(45) * 2.5 * ratio^2) / (2.5ratio)^2
        @test drops[1] - drops[2] ≈ main_loss * 0.6^2 / (2 * 993.22 * 0.01^2) rtol = 1e-3
        @test -drops[2] ≈ side_loss * 0.4^2 / (2 * 993.22 * 0.004^2) rtol = 1e-3
    end
end

@testset "509c. Y-Junction (TL, MA)" begin
    liquid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    energy = NuriNetwork.tl_internal_energy(liquid, 310.0, 2e5).value
    z = [2.02e5, 320.0, 2.01e5, 300.0, 2.0e5, 310.0, 0.6, -0.9, 0.3, 2.005e5, 8e4, -1.1e5, 3e4, energy,
        320.0, 312.0, 310.0]
    component = NuriNetwork.with_domain_parameters(YJunctionTL(), ntuple(_ -> liquid, 6))
    @test isempty(junction_jacobian_mismatches(component, z, [0.3, 0.0, 0.5]))
    air = NuriNetwork.DEFAULT_MOIST_AIR
    z = [2.02e5, 320.0, 0.01, 2.01e5, 300.0, 0.005, 2.0e5, 310.0, 0.008, 0.06, -0.09, 0.03, 2.005e5,
        2e4, -2.9e4, 9e3, 6e-4, -7.5e-4, 1.5e-4, 312.0, 0.0083]
    component = NuriNetwork.with_domain_parameters(YJunctionMA(), ntuple(_ -> air, 9))
    @test isempty(junction_jacobian_mismatches(component, z, [0.3, 0.0, 0.5]))
    # B로 모임: A 0.6 (TL) / 0.06 (MA) kg/s 들어옴, B로 나감, C는 저장조에서 들어옴.
    # 센서 방향: A, B는 접합부로 들어가는 쪽, C는 접합부에서 나가는 쪽이 양이다.
    outputs = junction_tl_outputs(YJunctionTL(), 0.6, -1.0)
    @test outputs[5] ≈ outputs[1] + outputs[3] atol = 1e-12
    @test outputs[6] ≈ outputs[2] + outputs[4] atol = 1e-6 * abs(outputs[4])
    @test outputs[5] < 0
    outputs = junction_ma_outputs(YJunctionMA(), 0.06, -0.1)
    @test outputs[7] ≈ outputs[1] + outputs[4] atol = 1e-12
    @test outputs[8] ≈ outputs[2] + outputs[5] atol = 1e-6 * abs(outputs[5])
    @test outputs[9] ≈ outputs[3] + outputs[6] atol = 1e-12
end

@testset "509c. Cross-Junction (IL)" begin
    @testset "1. 매개변수와 모드" begin
        @test_throws ArgumentError CrossJunctionIL(; initial_configuration=:converging)
        @test_throws ArgumentError CrossJunctionIL(; diverging_straight_loss=[0.1, 0.2, 0.3])
        @test_throws ArgumentError CrossJunctionIL(; converging_turning_loss=-0.1)
        @test_throws ArgumentError CrossJunctionIL(; area_side_m2=0)
        junction = CrossJunctionIL(; CROSS_JUNCTION_PROBE_KEYWORDS...)
        @test NuriNetwork.component_states(junction) == 4
        @test NuriNetwork.initial_states(junction) == [1.0, 1.0, 1.0, 1.0]
        # 기준 포트 K = 0, 맞은편 직진, 다음 포트 (순환 A → B → C → D)와 앞 포트는 꺾임.
        targets(mode) = NuriNetwork.cross_junction_target_losses(junction, mode)
        @test targets(1) == (0.0, 0.21, 0.11, 0.21)
        @test targets(6) == (0.41, 0.0, 0.41, 0.31)
        @test targets(10) == (0.71, 0.0, 0.61, 0.51)
        @test targets(13) == (0.0, 0.91, 0.81, 0.91)
        @test targets(14) == (0.91, 0.0, 0.91, 0.81)
        # 흐름 부호 (들어옴 양)로 모드를 고른다. 꺼진 무리 (수직)는 앞 모드를 유지한다.
        @test NuriNetwork.cross_junction_flow_mode(junction, (1.0, 1.0, -1.0, -1.0), 1e-3, 0) == 9
        @test NuriNetwork.cross_junction_flow_mode(junction, (-1.0, 1.0, -1.0, 1.0), 1e-3, 0) == 14
        @test NuriNetwork.cross_junction_flow_mode(CrossJunctionIL(), (1.0, 1.0, -1.0, -1.0), 1e-3, 3) == 3
        @test NuriNetwork.cross_junction_flow_mode(CrossJunctionIL(), (1.0, 1e-4, -1.0, 0.0), 1e-3, 5) == 5
        @test NuriNetwork.initial_mode(CrossJunctionIL(; initial_configuration=:converging_to_c)) == 7
    end

    @testset "2. 야코비안" begin
        junction = CrossJunctionIL(; CROSS_JUNCTION_PROBE_KEYWORDS...)
        z = [2.02e5, 2.01e5, 2.0e5, 1.99e5, 0.6, 0.3, -0.5, -0.4, 2.005e5]
        @test isempty(junction_jacobian_mismatches(junction, z, [0.0, 0.21, 0.11, 0.21]))
        @test isempty(junction_jacobian_mismatches(junction, [z[1:4]; 1e-4; -2e-4; 3e-5; 7e-5; z[9]],
            [0.3, 0.4, 0.5, 0.6]))
    end

    @testset "3. Idelchik 목표 계수" begin
        @test_throws ArgumentError CrossJunctionIL(; loss_model=:crane)
        @test_throws ArgumentError CrossJunctionIL(; saturation_ratio=0.5)
        @test_throws ArgumentError CrossJunctionIL(; smoothing_factor=1)
        junction = CrossJunctionIL(; area_main_m2=0.01, area_side_m2=0.004, loss_model=:idelchik)
        @test NuriNetwork.initial_states(junction) == [1.0, 1.0, 1.0, 1.0]
        losses(mode, flows) = NuriNetwork.cross_junction_idelchik_losses(junction, mode, flows, 1e-3)
        # C로 모임: A 0.5, B = D 0.25. q = 0.5, 가지 비 0.25 → 0.5 + (0.25 − 0.5)/0.995, D/B 비 1 → 0.8.
        q = 0.5
        main_converging = (1 + q^2 - q^2 * (1 + q) / (0.75 + 0.25q)^2) / q^2
        side = 0.5 - 0.25 / 0.995
        converging_side(r, g) = (1 + (2.5r)^2 - 8r^2 * (1 / r - g)^2 / (4 - g * r)) / (2.5r)^2
        converging = losses(7, (0.5, 0.25, -1.0, 0.25))
        @test converging[1] ≈ main_converging rtol = 1e-12
        @test converging[2] ≈ converging_side(side, 1.8) rtol = 1e-12
        @test converging[4] ≈ converging_side(side, 1 + 1 / 0.8) rtol = 1e-12
        @test converging[3] == 0
        # C에서 나뉨: 같은 비. A′(R)(1 + R²)/R², R = 2.5 x′.
        velocity_ratio = 2.5side
        blend = tanh(4 * (velocity_ratio - 0.8) / 0.8)
        diverging = losses(3, (-0.5, -0.25, 1.0, -0.25))
        @test diverging[1] ≈ 0.4 rtol = 1e-12
        @test diverging[2] ≈ (0.5 * (1 + blend) + 0.45 * (1 - blend)) * (1 + velocity_ratio^2) / velocity_ratio^2 rtol = 1e-12
        @test diverging[2] == diverging[4]
        # 흐름 비 포화 (0.2)와 유효하지 않은 모드.
        @test losses(3, (-0.9, -0.05, 1.0, -0.05)) == losses(3, (-0.8, -0.1, 1.0, -0.1))
        @test losses(1, (1.0, -0.5, -0.25, -0.25)) == (1.0, 1.0, 1.0, 1.0)
    end

    @testset "4. 정상 압력차" begin
        # D로 모임: A 0.5, B 0.2, C 0.3 kg/s. 정상에서 K = 목표 계수 (기준 D, 맞은편 B 직진, A·C 꺾임).
        junction = CrossJunctionIL(; CROSS_JUNCTION_PROBE_KEYWORDS...)
        system = build_cross_junction_system(junction, (0.5, 0.2, 0.3))
        drops = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05,
            n_steps=2).outputs["net"][:, end]
        density = 993.22
        drop(loss, flow, area) = loss * flow^2 / (2 * density * area^2)
        @test drops[1] ≈ drop(0.41, 0.5, 0.01) rtol = 1e-3
        @test drops[2] ≈ drop(0.31, 0.2, 0.004) rtol = 1e-3
        @test drops[3] ≈ drop(0.41, 0.3, 0.01) rtol = 1e-3
    end
end

# 십자 접합부 열액체·습공기 회로: A, B, C로 저장조에서 유량원이 넣고 D에서 저장조로 나간다.
# 출력: A, B, C, D 유량 센서 (A–C는 접합부로 들어가는 쪽, D는 나가는 쪽이 양).
function cross_junction_outputs(junction, flows, reservoir, sensor, source)
    network = PhysicalNetwork()
    for (index, name) in enumerate(("a", "b", "c"))
        add_component!(network, "reservoir_$name", reservoir(index), "$(name)0")
        add_component!(network, "source_$name", source(), "$(name)0", "$(name)1")
        add_component!(network, "sensor_$name", sensor(), "$(name)1", name)
    end
    add_component!(network, "junction", junction, "a", "b", "c", "d")
    add_component!(network, "sensor_d", sensor(), "d", "d1")
    add_component!(network, "reservoir_d", reservoir(4), "d1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (index, flow) in enumerate(flows)
        add_block!(system, "u$index", NuriSystem.Constant(flow))
        connect!(system, ("u$index", 1), ("net", index))
    end
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "509c. Cross-Junction (TL, MA)" begin
    temperatures = (320.0, 300.0, 310.0, 305.0)
    humidities = (0.01, 0.005, 0.008, 0.006)
    @testset "1. 포트와 야코비안" begin
        liquid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        component = NuriNetwork.with_domain_parameters(CrossJunctionTL(; CROSS_JUNCTION_PROBE_KEYWORDS...),
            ntuple(_ -> liquid, 8))
        @test length(NuriNetwork.port_domains(component)) == 8
        @test NuriNetwork.component_internals(component) == 14
        energy = NuriNetwork.tl_internal_energy(liquid, 310.0, 2e5).value
        z = [2.02e5, 320.0, 2.01e5, 300.0, 2.0e5, 310.0, 1.99e5, 305.0, 0.5, 0.2, 0.3, -1.0, 2.005e5,
            7e4, 2.5e4, 4e4, -1.35e5, energy, 320.0, 300.0, 310.0, 311.0]
        @test isempty(junction_jacobian_mismatches(component, z, [0.41, 0.31, 0.41, 0.0]))
        air = NuriNetwork.DEFAULT_MOIST_AIR
        component = NuriNetwork.with_domain_parameters(CrossJunctionMA(; CROSS_JUNCTION_PROBE_KEYWORDS...),
            ntuple(_ -> air, 12))
        @test length(NuriNetwork.port_domains(component)) == 12
        @test NuriNetwork.component_internals(component) == 15
        z = [2.02e5, 320.0, 0.01, 2.01e5, 300.0, 0.005, 2.0e5, 310.0, 0.008, 1.99e5, 305.0, 0.006,
            0.05, 0.02, 0.03, -0.1, 2.005e5, 1.6e4, 6e3, 9e3, -3.1e4, 5e-4, 1e-4, 2.4e-4, -8.4e-4, 312.0, 0.0084]
        @test isempty(junction_jacobian_mismatches(component, z, [0.41, 0.31, 0.41, 0.0]))
    end

    @testset "2. 혼합과 보존" begin
        supply = (pressure_spec=:specified, reservoir_pressure_Pa=2e5, area_m2=100.0)
        reservoir_tl(index) = ReservoirTL(; supply..., reservoir_temperature_K=temperatures[index])
        outputs = cross_junction_outputs(CrossJunctionTL(; CROSS_JUNCTION_PROBE_KEYWORDS...), (0.5, 0.2, 0.3),
            reservoir_tl, FlowRateSensorTL, () -> FlowRateSourceTL(; area_m2=0.01))
        @test outputs[7] ≈ outputs[1] + outputs[3] + outputs[5] rtol = 1e-12
        @test outputs[8] ≈ outputs[2] + outputs[4] + outputs[6] rtol = 1e-9
        reservoir_ma(index) = ReservoirMA(; supply..., temperature_spec=:specified,
            reservoir_temperature_K=temperatures[index], humidity_spec=:specific_humidity,
            humidity_value=humidities[index])
        outputs = cross_junction_outputs(CrossJunctionMA(; CROSS_JUNCTION_PROBE_KEYWORDS...), (0.05, 0.02, 0.03),
            reservoir_ma, () -> FlowRateSensorMA(; energy_flow=true, vapor_flow=true), FlowRateSourceMA)
        @test outputs[10] ≈ outputs[1] + outputs[4] + outputs[7] rtol = 1e-10
        @test outputs[11] ≈ outputs[2] + outputs[5] + outputs[8] rtol = 1e-8
        @test outputs[12] ≈ outputs[3] + outputs[6] + outputs[9] rtol = 1e-8
        @test outputs[12] / outputs[10] ≈ (0.05 * 0.01 + 0.02 * 0.005 + 0.03 * 0.008) / 0.1 rtol = 1e-4
        # Idelchik 꼴 (C로 모임): 열액체 보존.
        idelchik = CrossJunctionTL(; area_main_m2=0.01, area_side_m2=0.004, loss_model=:idelchik)
        outputs = cross_junction_outputs(idelchik, (0.5, 0.2, -1.0), reservoir_tl, FlowRateSensorTL,
            () -> FlowRateSourceTL(; area_m2=0.01))
        @test outputs[7] ≈ outputs[1] + outputs[3] + outputs[5] atol = 1e-12
        @test outputs[8] ≈ outputs[2] + outputs[4] + outputs[6] atol = 1e-6 * abs(outputs[6])
    end
end
