# 511a 두 상의 질량·에너지 합과 벽 열전달을 독립적으로 확인한다.
module ReceiverAccumulatorChecks

using Test
using NuriNetwork
using NuriNetwork: component_states, component_internals, component_outputs, initial_states, receiver_zones,
    receiver_rates, two_phase_specific_volume, NetworkPoint, LocalView, evaluate!, component_outputs!

function verify_receiver(pressure, fraction, subcool, superheat)
    storage = ReceiverAccumulator2P(initial_pressure_Pa=pressure, initial_liquid_fraction=fraction,
        subcooling_K=subcool, superheating_K=superheat)
    states = initial_states(storage)
    zones = receiver_zones(storage, states...)
    @test component_states(storage) == 5
    @test component_internals(storage) == 8
    @test component_outputs(storage) == 1
    @test zones.occupied ≈ storage.volume_m3
    @test zones.level ≈ fraction
    @test zones.vapor_temperature - zones.liquid_temperature ≈ subcool + superheat atol=1e-10
    wall = 385.0
    side = 2 * storage.volume_m3 * sqrt(pi / storage.tank_area_m2)
    heat = (storage.tank_area_m2 + fraction * side) * 100 * (wall - zones.liquid_temperature) +
        (storage.tank_area_m2 + (1 - fraction) * side) * 20 * (wall - zones.vapor_temperature)
    nodes = [pressure, states[5], pressure, states[4], pressure, states[5], pressure, states[4], wall]
    point = NetworkPoint(vcat(nodes, zeros(8)), states, Float64[], 0.0)
    view = LocalView(collect(1:9), 10:17, 1:5, 1:0, 1:1, 1:0)
    residual = zeros(17)
    jacobian = zeros(17,17)
    evaluate!(residual, jacobian, storage, view, point, nothing)
    @test all(isfinite, jacobian)
    @test residual[9] ≈ heat
    @test maximum(abs, residual[10:end]) < 1e-9
    @test jacobian[9,9] ≈ zones.liquid_wall + zones.vapor_wall
    output = zeros(1)
    component_outputs!(output, storage, view, point, nothing)
    @test output[1] ≈ fraction
    # 두 상 중간의 엔탈피를 가진 유체가 어느 포트에 들어와도 같은 비율로 분리된다.
    liquid = zones.liquid_sat + pressure * two_phase_specific_volume(storage.fluid, 0.0, pressure)
    vapor = zones.vapor_sat + pressure * two_phase_specific_volume(storage.fluid, 1.0, pressure)
    for i in 1:4, quality in (0.1, 0.4, 0.85)
        flow = 0.21
        power = flow * (liquid * (1 - quality) + vapor * quality)
        flows = ntuple(j -> i == j ? flow : 0.0, 4)
        powers = ntuple(j -> i == j ? power : 0.0, 4)
        inlet = zones.liquid_sat + quality * (zones.vapor_sat - zones.liquid_sat)
        rates = receiver_rates(storage, zones, wall, flows, powers, ntuple(j -> inlet, 4))
        @test rates[2] ≈ flow * (1 - quality)
        @test rates[3] ≈ flow * quality
        @test rates[2] + rates[3] ≈ flow
        energy_rate = rates[2] * states[4] + rates[3] * states[5] + rates[4] * states[2] + rates[5] * states[3]
        @test energy_rate ≈ power + heat rtol=1e-12
    end
    # 과잉 내부 에너지와 부족 내부 에너지에 따른 증발 및 응축 방향 검사.
    for offset in (-100.0, 100.0)
        liquid_energy = zones.liquid_sat + max(offset, 0.0)
        vapor_energy = zones.vapor_sat + min(offset, 0.0)
        changed = receiver_zones(storage, pressure, states[2], states[3], liquid_energy, vapor_energy)
        zeros4 = (0.0, 0.0, 0.0, 0.0)
        rates = receiver_rates(storage, changed, changed.liquid_temperature, zeros4, zeros4, zeros4)
        @test rates[2] * offset < 0
        @test rates[3] == -rates[2]
        @test abs(rates[2] * liquid_energy + rates[3] * vapor_energy +
            rates[4] * states[2] + rates[5] * states[3]) < 1e-8
    end
end

@testset "511a 수액기 질량과 에너지" begin
    for pressure in (101325.0, 500000.0, 3000000.0), fraction in (0.16, 0.5, 0.84)
        verify_receiver(pressure, fraction, 0.0, 0.0)
        verify_receiver(pressure, fraction, 5.0, 10.0)
    end
    @test_throws ArgumentError ReceiverAccumulator2P(volume_m3=0.0)
    @test_throws ArgumentError ReceiverAccumulator2P(tank_area_m2=-0.1)
    @test_throws ArgumentError ReceiverAccumulator2P(area_AV_m2=NaN)
    @test_throws ArgumentError ReceiverAccumulator2P(time_constant_s=0.0)
    @test_throws ArgumentError ReceiverAccumulator2P(initial_liquid_fraction=0.01)
    @test_throws ArgumentError ReceiverAccumulator2P(superheating_K=-1.0)
    @test_throws ArgumentError ReceiverAccumulator2P(model=:invalid)
    @test_throws ArgumentError initial_states(ReceiverAccumulator2P(initial_pressure_Pa=2.5e7))
end

end
