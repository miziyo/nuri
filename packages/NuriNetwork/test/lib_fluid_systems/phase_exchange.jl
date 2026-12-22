# 510a 열교환기의 포트·상변화·초깃값 및 설계점 열수지.
module PhaseExchangeTests
using Test, NuriNetwork
const Network = NuriNetwork

@testset "510a 응축기·증발기" begin
    hot = (energy_spec=:enthalpy, initial_pressure_Pa=999500.0, initial_enthalpy_J_kg=2.5e6)
    cold = (initial_pressure_Pa=101325.0, initial_temperature_K=293.15)
    for kind in (SystemLevelHeatExchanger2P2P, SystemLevelCondenserEvaporator2PG,
            SystemLevelCondenserEvaporator2PMA, SystemLevelCondenserEvaporator2PTL)
        for mass in (0.001, 0.0015), outlet in (2.38e6, 2.44e6, 2.55e6)
            model = kind(; side_1=hot, side_2=cold, rated_flow_kg_s=mass, outlet_J_kg=outlet)
            @test model.rated_W ≈ mass * abs(outlet - 2.5e6)
            @test model.design_gap_K ≈ 452.90718334659994 - 293.15
            @test length(Network.initial_states(model)) == Network.component_states(model)
            @test length(Network.initial_internals(model)) == Network.component_internals(model)
            @test Network.component_outputs(model) == 2
            @test length(Network.port_domains(model)) == length(Network.port_node_suffixes(model))
        end
        @test_throws ArgumentError kind(; side_1=hot, rated_W=100, rated_flow_kg_s=0.001, outlet_J_kg=2.4e6)
        @test_throws ArgumentError kind(; rated_W=0.0)
        @test_throws ArgumentError kind(; design_gap_K=0.0)
        @test_throws ArgumentError kind(; rated_flow_kg_s=0.001)
        @test_throws ArgumentError kind(; side_1=hot, rated_flow_kg_s=0.001, outlet_J_kg=2.5e6)
    end
    for kind in (CondenserEvaporator2PG, CondenserEvaporator2PMA,
            CondenserEvaporatorTL2P, PlateCondenserEvaporatorTL2P)
        model = kind(; wall_K_W=0.001, fouling_m2K_W=0)
        @test model.resistance_K_W == 0.001
        @test Network.component_outputs(model) == 2
        @test length(Network.initial_states(model)) == Network.component_states(model)
        @test length(Network.initial_internals(model)) == Network.component_internals(model)
        @test_throws ArgumentError kind(; wall_K_W=-0.001)
        @test_throws ArgumentError kind(; length_m=0)
        @test_throws ArgumentError kind(; rated_W=100.0)
        @test_throws ArgumentError kind(; side_1=(fluid_inertia=true,))
    end
    @test_throws ArgumentError CondenserEvaporator2PG(; tubes=1.5)
    @test_throws ArgumentError PlateCondenserEvaporatorTL2P(; plates=2)
    @test_throws ArgumentError PlateCondenserEvaporatorTL2P(; enlargement=0.9)
    plate = PlateCondenserEvaporatorTL2P()
    @test plate.resistance_K_W ≈ 2e-4 / (25 * 0.5 * 1.17)
    @test CondenserEvaporator2PG().resistance_K_W ≈ 2e-4 / (25 * π * 0.05)
end
# 관통 유량이 있을 때 2상 유로의 벽 열유량과 자동 미분을 양방향에서 검사한다.
function phase_balance(model, rate, wall)
    pipe = model.first
    states = Network.initial_states(pipe)
    pressure, energy = states[1:2]
    z = vcat([pressure, energy, pressure, energy, wall], Network.initial_internals(pipe))
    view = Network.LocalView(collect(1:5), 6:length(z), 1:length(states), 1:0, 1:0, 1:0)
    z[6] = rate
    z[9] = -rate
    residual = zeros(length(z))
    jacobian = zeros(length(z),length(z))
    point = Network.NetworkPoint(z, states, Float64[], 0.0)
    Network.phase_equations!(residual, jacobian, pipe, view, point, nothing)
    return -residual[end], -jacobian[end,5]
end

@testset "510a 관통 유량과 벽 온도 편미분" begin
    for settings in ((initial_temperature_K=320.0,), (initial_temperature_K=420.0,),
            (energy_spec=:quality, initial_quality=0.35))
        model = CondenserEvaporator2PG(; side_1=settings)
        for rate in (0.001, 0.04, 0.15)
            for wall in (295.0, 445.0)
                power, derivative = phase_balance(model, rate, wall)
                reverse_power, _ = phase_balance(model, -rate, wall)
                @test power ≈ reverse_power
                @test derivative > 0
                @test sign(power) == sign(wall - 350)
                step = 1e-4
                plus = first(phase_balance(model, rate, wall + step))
                minus = first(phase_balance(model, rate, wall - step))
                @test derivative ≈ (plus - minus) / (2 * step) rtol=1e-6
            end
        end
    end
end

# 유로 양 끝의 온도가 달라도 유량 및 열 포트에서 들어오는 질량과 에너지가 보존되어야 한다.
function storage_check(pipe, weight, temperature, supply)
    values = Network.initial_states(pipe)
    values[2] = temperature
    pressure = values[1]
    moist = pipe isa PipeMA
    if moist
        humidity = values[3]
        constant = Network.moist_air_gas_constant(pipe.air, humidity)
        capacity = Network.moist_air_specific_heat(pipe.air, temperature, humidity)
        enthalpy = Network.moist_air_enthalpy(pipe.air, temperature, humidity)
    else
        constant = Network.specific_gas_constant(pipe.gas.model)
        capacity = Network.gas_specific_heat(pipe.gas)
        enthalpy = Network.gas_enthalpy(pipe.gas, temperature)
    end

    nodes = collect(1:length(Network.port_domains(pipe)))
    unknowns = vcat(zeros(length(nodes)), Network.initial_internals(pipe))
    view = Network.LocalView(nodes, length(nodes)+1:length(unknowns), 1:length(values), 1:0, 1:0, 1:0)
    unknowns[view.internals[1]] = supply
    unknowns[view.internals[2]] = supply * enthalpy
    unknowns[last(view.internals)] = 125.0
    if moist
        unknowns[view.internals[3]] = supply * humidity
        unknowns[last(nodes)] = temperature
    end
    point = Network.NetworkPoint(unknowns, values, Float64[], 0.0)
    rates = zeros(length(values))
    Network.state_derivatives!(rates, pipe, view, point, nothing)
    Network.phase_storage_rates!(rates, pipe, view, point)

    average = pipe.initial_temperature_K + weight * (temperature - pipe.initial_temperature_K)
    volume = pipe.area_m2 * pipe.length_m
    mass = pressure * volume / (constant * average)
    mass_rate = mass * (rates[1] / pressure - weight * rates[2] / average)
    energy_rate = mass_rate * (enthalpy - constant * temperature) + mass * (capacity - constant) * rates[2]
    @test mass_rate ≈ supply atol=1e-13
    @test energy_rate ≈ 125.0 + supply * enthalpy atol=1e-8
    if moist
        @test rates[3] ≈ 0.0 atol=1e-13
    end
end

@testset "510a 정체 기체와 습공기 질량 및 에너지" begin
    gas = CondenserEvaporator2PG().second
    moist = CondenserEvaporator2PMA(; side_2=(humidity_spec=:specific_humidity, initial_humidity=0.001)).second
    for temperature in (285.0, 293.15, 310.0)
        for rate in (-2e-4, 0.0, 2e-4)
            storage_check(gas, 0.25, temperature, rate)
            storage_check(moist, 0.5, temperature, rate)
        end
    end
end
end
