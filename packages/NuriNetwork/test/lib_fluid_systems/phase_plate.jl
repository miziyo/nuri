# 510a 판형 TL-2P. 기하, 상별 초기 배치, R2026a 과열 증기 순간값과 저장 에너지 수지를 확인한다.
module PhasePlateChecks
using Test
using NuriNetwork
const Network = NuriNetwork

@testset "510a 전열판과 병렬 유로" begin
    for count in (3, 13, 25, 49), gap in (0.002, 0.005), enlargement in (1.0, 1.17)
        plate = PlateCondenserEvaporatorTL2P(plates=count, length_m=1.2, width_m=0.3,
            gap_m=gap, enlargement=enlargement)
        law = Network.phase_plate_law(plate)
        area = 1.2 * 0.3 * count * enlargement
        section = (count + 1) * gap * 0.3 / 2
        @test plate.plate_count == count
        @test law.geometry.heat_area_m2 ≈ area
        @test law.geometry.diameter_m ≈ 2 * gap / enlargement
        @test law.geometry.flow_area_m2 ≈ section
        @test plate.resistance_K_W ≈ 2e-4 / area
        @test Network.component_states(plate) == length(Network.initial_states(plate)) == 7
        @test Network.plate_pressure_drop(law, 0.0, 1.0, 1.4e-5) == 0
        for flow in (1e-4, 0.01, 0.3)
            forward = Network.plate_pressure_drop(law, flow, 0.525, 1.4e-5)
            @test forward > 0
            @test Network.plate_pressure_drop(law, -flow, 0.525, 1.4e-5) ≈ -forward
        end
    end
end

@testset "510a 혼합물·단상 초기 배치" begin
    for pressure in (101325.0, 5e5), quality in (0.0, 0.01, 0.35, 0.9, 1.0)
        settings = (energy_spec=:quality, initial_quality=quality, initial_pressure_Pa=pressure)
        plate = PlateCondenserEvaporatorTL2P(side_2=settings)
        values = Network.initial_states(plate)
        mixed = 0 < quality < 1
        @test Network.phase_plate_starts_mixed(plate.second, values[3:5]) == mixed
        @test Network.component_states(plate) == length(values) == (mixed ? 5 : 7)
        converted = PlateCondenserEvaporatorTL2P(side_2=(energy_spec=:internal_energy,
            initial_internal_energy_J_kg=values[4], initial_pressure_Pa=pressure))
        @test Network.component_states(converted) == length(values)
        if mixed
            @test values == vcat(Network.initial_states(plate.first), Network.initial_states(plate.second))
        else
            @test values[6] == values[4]
            @test values[7] == values[2]
        end
    end
    tube = CondenserEvaporatorTL2P()
    @test tube.plate_count == 0
    @test Network.component_states(tube) == 5
end

@testset "510a 판형 증기 압력 손실과 양쪽 저장량" begin
    # R2026a 7번 4조건, 420 K, 공통 초기 압력 101325 Pa. 0초 질량과 1 ms 포트 자료.
    plate = PlateCondenserEvaporatorTL2P(side_2=(initial_temperature_K=420.0,))
    values = Network.initial_states(plate)
    law = Network.phase_plate_law(plate)
    volume = law.geometry.flow_area_m2 * law.geometry.length_m
    @test volume ≈ 0.0325
    @test Network.tl_density(plate.first.fluid, values[2], values[1]).value * volume ≈ 32.27757218234 rtol=1e-11
    @test values[5] * volume ≈ 0.01704595478638 rtol=1e-11
    @test law.geometry.heat_area_m2 ≈ 14.625
    values .= [101325.002514, 293.1500378685, 101321.851204, 2577792.87103,
        0.01705196757624 / volume, 2578024.708757, 293.1499999962]
    properties = Network.phase_plate_properties(plate.second.fluid, values[3], values[6], values[4])
    flow = 0.003206565450543
    drop = Network.plate_pressure_drop(law, flow, values[5], properties.viscosity)
    @test drop ≈ 101325 - values[3] atol=1e-7
    nodes = [101325.0, 293.1500366452, 101325.0, 293.1500366452,
        101325.0, 2578013.260299, 101325.0, 2578013.260299]
    unknowns = vcat(nodes, Network.initial_internals(plate))
    view = Network.LocalView(collect(1:8), 9:length(unknowns), 1:7, 1:0, 1:2, 1:0)
    first = Network.phase_view(plate, view, 1)
    second = Network.phase_view(plate, view, 2)
    heat = 5112.041739523
    for i in 1:2
        columns = Network.pipe_port_columns(plate.first, first, i)
        unknowns[columns.flow] = -6.805085869536e-5
        unknowns[columns.energy] = -5.717203522794
        unknowns[Network.pipe_2p_column(second, i, 1)] = flow
        unknowns[Network.pipe_2p_column(second, i, 2)] = 8886.076065402
        unknowns[Network.pipe_2p_column(second, i, 3)] = values[4]
    end
    unknowns[last(first.internals)] = heat
    unknowns[last(second.internals)] = -heat
    unknowns[last(view.internals)] = -heat
    point = Network.NetworkPoint(unknowns, values, Float64[], 0.001)
    dx = zeros(7)
    Network.state_derivatives!(dx, plate, view, point, nothing)
    @test all(isfinite, dx)
    @test volume * dx[5] ≈ 2 * flow
    @test volume * (dx[5] * values[4] + values[5] * dx[4]) ≈ 2 * 8886.076065402 - heat
    inlet = Network.plate_storage(plate.first.fluid, values[1], values[7], volume)
    outlet = Network.plate_storage(plate.first.fluid, values[1], values[2], volume)
    mass_rate = ((inlet.mass_p + outlet.mass_p) * dx[1] + inlet.mass_t * dx[7] + outlet.mass_t * dx[2]) / 2
    @test mass_rate ≈ -2 * 6.805085869536e-5 rtol=1e-11
    mass = (inlet.rho + outlet.rho) * volume / 2
    liquid_power = mass_rate * outlet.u + (mass * outlet.cp - outlet.work) * dx[2] + outlet.energy_p * dx[1]
    @test liquid_power ≈ heat - 2 * 5.717203522794 rtol=1e-11
    outputs = zeros(2)
    Network.component_outputs!(outputs, plate, view, point, nothing)
    @test outputs == [heat, -heat]
end

@testset "510a 판형 혼합물의 구역 저장과 보존" begin
    options = (energy_spec=:quality, initial_quality=0.35, initial_pressure_Pa=101325.0)
    zone = (liquid=0.001, vapor=0.01, liquid_per_kg=4e4, vapor_per_kg=2e3)
    make_plate(parameters) = PlateCondenserEvaporatorTL2P(side_2=options, mixed_storage=parameters)
    @test_throws ArgumentError make_plate((liquid=0.2,))
    @test_throws ArgumentError make_plate(merge(zone, (liquid=0.99,)))
    @test_throws ArgumentError make_plate(merge(zone, (vapor=-0.01,)))
    @test_throws ArgumentError make_plate(merge(zone, (vapor_per_kg=Inf,)))
    @test_throws ArgumentError make_plate(merge(zone, (liquid_per_kg=-1.0,)))
    @test_throws ArgumentError PlateCondenserEvaporatorTL2P(mixed_storage=zone)
    @test_throws ArgumentError CondenserEvaporatorTL2P(side_2=options, mixed_storage=zone)
    plate = make_plate(zone)
    storage = plate.mixed_storage
    law = Network.phase_plate_law(plate)
    volume = law.geometry.flow_area_m2 * law.geometry.length_m
    values = Network.initial_states(plate)
    @test Network.component_states(plate) == length(values) == 7
    @test values[4] == values[6]
    @test values[2] == values[7]
    @test_throws DomainError Network.phase_plate_fractions(storage, -0.01)
    fluid = plate.second.fluid
    pressure = values[3]
    liquid = 1 / Network.two_phase_specific_volume(fluid, 0.0, pressure)
    vapor = 1 / Network.two_phase_specific_volume(fluid, 1.0, pressure)
    mixture = first(Network.zone_mixture(fluid, pressure, 0.35, 0.35))
    @test values[5] ≈ zone.liquid * liquid + zone.vapor * vapor + 0.989 * mixture
    for increase in (0.0, 1e-7, 1e-6)
        fractions = Network.phase_plate_fractions(storage, increase)
        @test fractions.liquid + fractions.mixed + fractions.vapor ≈ 1
        @test fractions.liquid ≈ zone.liquid * exp(-4e4 * increase)
        @test fractions.vapor ≈ zone.vapor * exp(-2e3 * increase)
        density = values[5] + increase / volume
        props = Network.phase_plate_current(plate, law, pressure, values[6], values[4], density)
        masses = [fractions.liquid * liquid, fractions.mixed * mixture, fractions.vapor * vapor]
        @test props.density ≈ sum(masses)
        @test sum(masses .* (volume * density / props.density)) ≈ volume * values[5] + increase
    end
    nodes = repeat([pressure, values[2]], 4)
    nodes[6] = values[4]
    nodes[8] = values[4]
    unknowns = vcat(nodes, Network.initial_internals(plate))
    view = Network.LocalView(collect(1:8), 9:length(unknowns), 1:7, 1:0, 1:2, 1:0)
    right = Network.phase_view(plate, view, 2)
    for i in 1:2
        unknowns[Network.pipe_2p_column(right, i, 1)] = 0.0003
        unknowns[Network.pipe_2p_column(right, i, 2)] = 360.0
    end
    unknowns[last(right.internals)] = -3200.0
    point = Network.NetworkPoint(unknowns, values, Float64[], 0.0)
    rates = zeros(7)
    Network.state_derivatives!(rates, plate, view, point, nothing)
    @test all(isfinite, rates)
    @test rates[5] * volume ≈ 0.0006
    @test volume * (rates[5] * values[4] + values[5] * rates[4]) ≈ 720 - 3200
end

end
