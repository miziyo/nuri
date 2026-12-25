# 미량 기체와 물방울이 있는 습공기 (혼합 습공기)를 검증한다: 물성, 부품 야코비안, 닫힌 체적의 물·미량 기체·에너지 보존,
# 물방울 분리, 습공기 부품과의 일치, 케이스 파일에서 고르는 규칙.
# moist_air_basic.jl의 moist_air_outputs와 gas_basic.jl의 gas_component_mismatches를 쓴다.

import NuriNetwork: MixtureComponent, MoistAirMixtureProperties, MoistAirMixturePropertiesMA, mixture_component,
    mixture_mass_fractions, moist_air_enthalpy, trace_gas_enthalpy, condensed_water_enthalpy

# 미량 기체와 물방울을 모두 따라가는 물성. 미량 기체는 건공기의 표를 쓰고 기체 상수만 이산화탄소의 값이다.
const MIXTURE_TEST_AIR = MoistAirMixtureProperties(; trace_gas_model=:track_fraction, enable_droplets=true)

mixture_with(air, C; keywords...) = with_domain_parameters(mixture_component(C; keywords...), (air,))

# 체적 출력 (W, p, T, RH, x_w, y_w, HR, x_g, y_g, r_d)의 한 열에서 기체 질량 [kg]과 조성.
function mixture_volume_state(air, outputs, column, volume_m3)
    p, T = outputs[2, column], outputs[3, column]
    x = (outputs[5, column], outputs[8, column], outputs[10, column])
    return p * volume_m3 / (moist_air_gas_constant(air, x) * T), T, x
end

# 저장조에서 관, 조임, 센서를 지나 다른 저장조로 가는 회로. `make`가 부품을 만든다.
function mixture_test_flow(properties, make)
    network = PhysicalNetwork()
    add_component!(network, "properties", properties, "n0")
    add_component!(network, "inlet", make(ReservoirMA; pressure_spec=:specified, reservoir_pressure_Pa=1.05e5,
        temperature_spec=:specified, reservoir_temperature_K=305.0, humidity_value=0.5, area_m2=1e-3), "n0")
    add_component!(network, "pipe", make(PipeMA; length_m=2, area_m2=1e-3, hydraulic_diameter_m=0.0357,
        initial_temperature_K=300.0), "n0", "n1", "h")
    add_component!(network, "wall", TemperatureSource(; temperature_K=320.0), "h")
    add_component!(network, "orifice", make(LocalRestrictionMA; restriction_type=:fixed, restriction_area_m2=2e-4,
        area_m2=1e-3), "n1", "n2")
    add_component!(network, "flow", make(FlowRateSensorMA; volumetric_flow=true, energy_flow=true, vapor_flow=true),
        "n2", "n3")
    add_component!(network, "state", make(PressureTemperatureSensorMA; temperature=true), "n1")
    add_component!(network, "humidity", make(MoistureTraceGasSensorMA; humidity_spec=:wet_bulb_temperature), "n1")
    add_component!(network, "outlet", make(ReservoirMA; area_m2=1e-3), "n3")
    return network
end

@testset "미량 기체와 물방울이 있는 습공기 (MA)" begin
    air = MIXTURE_TEST_AIR

    @testset "1. 조성과 물성" begin
        # 습도 지정마다 미량 기체의 질량 분율과 몰분율이 서로 맞는다.
        for (spec, value) in ((:relative_humidity, 0.4), (:specific_humidity, 0.01), (:mole_fraction, 0.02),
                (:humidity_ratio, 0.012), (:wet_bulb_temperature, 293.0))
            x_w, x_g = mixture_mass_fractions(air, 1.1e5, 303.0, spec, value, :mass_fraction, 0.2)
            @test x_g == 0.2
            y_g = x_g * air.trace_gas_constant_J_kgK / moist_air_gas_constant(air, (x_w, x_g, 0.0))
            again = mixture_mass_fractions(air, 1.1e5, 303.0, spec, value, :mole_fraction, y_g)
            @test all(isapprox.(again, (x_w, x_g); rtol=1e-12))
        end
        # 미량 기체가 없으면 습공기의 식과 같다.
        for spec in (:relative_humidity, :humidity_ratio, :wet_bulb_temperature)
            value = spec === :wet_bulb_temperature ? 293.0 : 0.01
            x_w, _ = mixture_mass_fractions(air, 1.1e5, 303.0, spec, value, :mass_fraction, 0.0)
            @test x_w ≈ moist_air_specific_humidity(DEFAULT_MOIST_AIR, 1.1e5, 303.0, spec, value) rtol = 1e-12
        end
        # 물방울의 엔탈피는 습공기 1 kg마다 r_d h_d다.
        @test moist_air_enthalpy(air, 303.0, (0.01, 0.1, 0.02)) - moist_air_enthalpy(air, 303.0, (0.01, 0.1, 0.0)) ≈
            0.02 * condensed_water_enthalpy(air, 303.0)
    end

    @testset "2. 부품 야코비안" begin
        a = [1.3e5, 305.3, 0.01, 0.1, 0.003]
        b = [1.0e5, 300.7, 0.008, 0.12, 0.002]
        h = moist_air_enthalpy(air, 303.0, (0.009, 0.11, 0.0025))
        two_port(flow) = [flow, flow * 6e4, flow * 0.009, flow * 0.11, flow * 0.0025, h, 0.009, 0.11, 0.0025]
        for flow in (4e-3, -4e-3)
            ports = flow > 0 ? [a; b] : [b; a]
            resistance = mixture_with(air, FlowResistanceMA; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.01)
            @test isempty(gas_component_mismatches(resistance, ports, two_port(flow)))
            restriction = mixture_with(air, LocalRestrictionMA; maximum_area_m2=2e-5, area_m2=1e-3)
            @test isempty(gas_component_mismatches(restriction, ports, [two_port(flow); 1.1e5; 290.3; 304.1; 303.2];
                inputs=[1.5e-5]))
            separator = mixture_with(air, MoistureSeparatorMA)
            flows = two_port(flow)
            @test isempty(gas_component_mismatches(separator, ports, [flows[1:5]; -0.9 .* flows[1:5]; flows[6:9]]))
            source = mixture_with(air, FlowRateSourceMA; flow_type=:volumetric, volumetric_flow_conditions=:actual)
            source_values = [flow, flow * 6e4, -flow * 5.5e4, flow * 0.009, flow * 0.11, flow * 0.0025, h, 0.009, 0.11,
                0.0025, 304.1, 302.3, 303.7, 301.9]
            @test isempty(gas_component_mismatches(source, ports, source_values; inputs=[3e-3]))
            reservoir = mixture_with(air, ReservoirMA; trace_gas_input=true, droplet_input=true, area_m2=1e-3)
            @test isempty(gas_component_mismatches(reservoir, a, flows[1:5]; inputs=[0.12, 0.004]))
            pipe = mixture_with(air, PipeMA; wall_condensation=true, moisture_trace_gas_source=:controlled)
            # 운동 에너지의 기울기가 차분의 반올림 오차보다 크도록 유량을 크게 준다.
            pipe_port(scale) = [30 * scale .* flows[1:5]; 1.2e5; 6e4; 304.3]
            @test isempty(gas_component_mismatches(pipe, [ports; 283.2; 301.3; 0.011; 0.1; 0.003],
                [pipe_port(1.0); pipe_port(-0.9); 12.0; 1.7; 3e-6; 2e-6; 1e-6]; states=[1.2e5, 303.1, 0.012, 0.1, 0.002]))
        end
        chamber = mixture_with(air, ConstantVolumeChamberMA; port_count=2, moisture_trace_gas_source=:controlled)
        flows = two_port(2e-3)[1:5]
        @test isempty(gas_component_mismatches(chamber, [a; b; 303.2; 301.3; 0.011; 0.1; 0.003],
            [flows; -flows; 12.0; 1.7; 3e-6; 2e-6; 1e-6]; states=[1.2e5, 303.1, 0.012, 0.1, 0.002]))
        converter = mixture_with(air, TranslationalMechanicalConverterMA)
        @test isempty(gas_component_mismatches(converter, [a; 0.1; 0.0; 303.2], [flows; 12.0];
            states=[1.2e5, 303.1, 0.012, 0.1, 0.002, 0.01]))
        for added in (1.3e-4, -1.3e-4), C in (MoistureSourceMA, TraceGasSourceMA)
            @test isempty(gas_component_mismatches(mixture_with(air, C), [301.7, 0.01, 0.1, 0.002], Float64[];
                inputs=[added, 318.4]))
        end
        wet_bulb = mixture_with(air, MoistureTraceGasSensorMA; humidity_spec=:wet_bulb_temperature)
        @test isempty(gas_component_mismatches(wet_bulb, a, [291.3]))
    end

    @testset "3. 닫힌 체적: 증발과 응결의 보존" begin
        # 마른 공기에서는 물방울이 증발하고, 넘치게 젖은 공기에서는 물방울이 생긴다. 물과 내부 에너지는 그대로다.
        for (humidity, droplets) in ((0.2, 0.01), (1.0, 0.0))
            network = PhysicalNetwork()
            add_component!(network, "properties", MoistAirMixturePropertiesMA(air), "n")
            chamber = mixture_component(ConstantVolumeChamberMA; volume_m3=2e-3, initial_temperature_K=310.0,
                saturation_humidity=1, initial_humidity=humidity, initial_droplets=droplets, initial_trace_gas=0.3,
                condensation_time_constant_s=0.05, evaporation_time_constant_s=0.05)
            add_component!(network, "chamber", chamber, "n", "h")
            add_component!(network, "cap", mixture_component(CapMA), "n")
            heat_W = humidity == 1.0 ? -20.0 : 0.0
            add_component!(network, "heat", HeatFlowRateSource(; heat_flow_W=heat_W), "ground", "h")
            t, outputs = moist_air_outputs(network; t_end=1.0, n_steps=5, rtol=1e-11, atol=1e-14)
            contents(column) = begin
                gas, T, x = mixture_volume_state(air, outputs, column, 2e-3)
                internal = gas * (moist_air_enthalpy(air, T, x) - moist_air_gas_constant(air, x) * T)
                return gas * (x[1] + x[3]), gas * x[2], internal
            end
            water, trace, energy = contents(1)
            # 체적실은 응결수를 내보내지 않는다 (모두 물방울이 된다).
            @test all(iszero, outputs[1, :])
            @test abs(outputs[10, end] - outputs[10, 1]) > 1e-3
            for column in 2:length(t)
                now = contents(column)
                @test now[1] ≈ water rtol = 1e-8
                @test now[2] ≈ trace rtol = 1e-8
                # Simscape처럼 비열과 엔탈피를 따로 표에서 읽으므로 드나든 에너지의 약 2e-5만큼 어긋난다.
                @test now[3] - energy ≈ heat_W * t[column] atol = 1e-6 * abs(energy) + 5e-5 * abs(heat_W * t[column])
            end
        end
    end

    @testset "4. 원천이 더한 물방울과 미량 기체" begin
        network = PhysicalNetwork()
        add_component!(network, "properties", MoistAirMixturePropertiesMA(air), "n")
        add_component!(network, "chamber", mixture_component(ConstantVolumeChamberMA; volume_m3=2e-3,
            moisture_trace_gas_source=:controlled), "n", "h", "s")
        add_component!(network, "cap", mixture_component(CapMA), "n")
        add_component!(network, "droplets", mixture_component(MoistureSourceMA; source_type=:constant,
            moisture_source_spec=:water_droplets, moisture_mass_flow_kg_s=2e-5, temperature_spec=:specified,
            moisture_temperature_K=310.0), "s")
        add_component!(network, "trace", mixture_component(TraceGasSourceMA; source_type=:constant,
            trace_gas_mass_flow_kg_s=1e-4, temperature_spec=:specified, trace_gas_temperature_K=330.0), "s")
        t, outputs = moist_air_outputs(network; t_end=2.0, n_steps=4, rtol=1e-11, atol=1e-14)
        gas_0, T_0, x_0 = mixture_volume_state(air, outputs, 1, 2e-3)
        gas, T, x = mixture_volume_state(air, outputs, length(t), 2e-3)
        @test gas * x[2] - gas_0 * x_0[2] ≈ 1e-4 * t[end] rtol = 1e-7
        @test gas * (x[1] + x[3]) - gas_0 * (x_0[1] + x_0[3]) ≈ 2e-5 * t[end] rtol = 1e-7
        energy(m, T, x) = m * (moist_air_enthalpy(air, T, x) - moist_air_gas_constant(air, x) * T)
        added = 1e-4 * trace_gas_enthalpy(air, 330.0) + 2e-5 * condensed_water_enthalpy(air, 310.0)
        @test energy(gas, T, x) - energy(gas_0, T_0, x_0) ≈ added * t[end] rtol = 5e-5
    end

    @testset "5. 물방울 분리" begin
        network = PhysicalNetwork()
        add_component!(network, "properties", MoistAirMixturePropertiesMA(air), "n0")
        add_component!(network, "inlet", mixture_component(ReservoirMA; droplet_ratio=0.01, trace_gas_value=0.2,
            humidity_value=1.0), "n0")
        add_component!(network, "source", mixture_component(FlowRateSourceMA; source_type=:constant,
            mass_flow_kg_s=0.1, power_spec=:none), "n0", "n1")
        add_component!(network, "separator", mixture_component(MoistureSeparatorMA; fraction_vapor_removed=0.0,
            fraction_droplets_removed=0.4), "n1", "n2")
        add_component!(network, "flow", mixture_component(FlowRateSensorMA; mass_flow=false, trace_gas_flow=true,
            droplet_flow=true), "n2", "n3")
        add_component!(network, "outlet", mixture_component(ReservoirMA), "n3")
        _, outputs = moist_air_outputs(network)
        # 출력: 분리기 (수증기, 물방울), 센서 (미량 기체, 물방울). 확산은 유량 0.1 kg/s에 견주어 작다.
        @test outputs[1, end] == 0
        @test outputs[2, end] ≈ 0.4 * 0.1 * 0.01 rtol = 1e-3
        @test outputs[3, end] ≈ 0.1 * 0.2 rtol = 1e-3
        @test outputs[4, end] ≈ 0.6 * 0.1 * 0.01 rtol = 1e-3
    end

    @testset "6. 습공기 부품과의 일치" begin
        # 미량 기체도 물방울도 없으면 습공기 회로와 같은 해다.
        plain(C; keywords...) = C(; keywords...)
        _, expected = moist_air_outputs(mixture_test_flow(MoistAirPropertiesMA(), plain); t_end=0.5, n_steps=4)
        _, mixed = moist_air_outputs(mixture_test_flow(MoistAirMixturePropertiesMA(), mixture_component); t_end=0.5,
            n_steps=4)
        @test mixed ≈ expected rtol = 1e-8
    end

    @testset "7. 케이스 파일" begin
        from_case(params; keywords...) =
            NuriNetwork.network_component_from_params(Dict{String, Any}(params); keywords...)
        # 스위치를 켠 부품만 혼합 습공기다. 끄면 혼합 습공기에만 있는 키는 쓰지 않는다.
        @test from_case(Dict("type" => "pipe_ma", "r_d_init" => 0.01)) == PipeMA()
        @test from_case(Dict("type" => "pipe_ma", "r_d_init" => 0.01); mixture=true) isa MixtureComponent{PipeMA}
        @test from_case(Dict("type" => "reservoir_ma", "water_droplets_input" => true)) isa MixtureComponent{ReservoirMA}
        @test from_case(Dict("type" => "moist_air_properties_ma", "enable_droplets" => true)) isa
            MoistAirMixturePropertiesMA
        @test from_case(Dict("type" => "moist_air_properties_ma", "trace_gas_model" => "none")) isa
            MoistAirPropertiesMA
        @test_throws ArgumentError from_case(Dict("type" => "pipe_ma", "droplets" => 0.01); mixture=true)
        # 물성 블록 하나가 회로망의 습공기 부품을 모두 바꾼다.
        block = NuriNetwork.physical_network_from_params(Dict{String, Any}("name" => "net",
            "type" => "physical_network", "component" => [
                Dict{String, Any}("name" => "air", "type" => "moist_air_properties_ma", "nodes" => ["n"],
                    "trace_gas_model" => "track_fraction"),
                Dict{String, Any}("name" => "tank", "type" => "reservoir_ma", "nodes" => ["n"], "trace_gas" => 0.2),
                Dict{String, Any}("name" => "gas", "type" => "moisture_trace_gas_sensor_ma", "nodes" => ["n"],
                    "trace_gas_on" => true, "humidity_on" => false)]))
        system = BlockSystem()
        add_block!(system, "net", block)
        result = simulate_moist_air(system, BDF, 0.1; n_steps=1)
        @test result.outputs["net"][end, end] ≈ 0.2 rtol = 1e-9
    end

    @testset "8. 매개변수 검사" begin
        @test_throws ArgumentError MoistAirMixtureProperties(; trace_gas_model=:carbon_dioxide)
        @test_throws ArgumentError MoistAirMixtureProperties(; trace_gas_model=:track_properties)
        @test_throws ArgumentError mixture_component(PipeMA; fraction_entrained=1.2)
        @test_throws ArgumentError mixture_component(PipeMA; evaporation_time_constant_s=0)
        @test_throws ArgumentError mixture_component(ReservoirMA; droplet_ratio=-0.1)
        @test_throws ArgumentError mixture_component(ReservoirMA; trace_gas_spec=:ppm)
        @test_throws ArgumentError mixture_component(MoistureSeparatorMA; fraction_droplets_removed=2)
        @test_throws ArgumentError mixture_component(FlowRateSensorMA; mass_flow=false)
    end
end
