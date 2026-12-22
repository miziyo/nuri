# 512a. 열량과 상 경계 위치를 보존식 및 독립 구적과 대조한다.
module ThreeZonePipeChecks
using Test, NuriNetwork
using NuriNetwork: zone_transfer, zone_quality_factor, zone_sensible, two_phase_initial_energy,
    two_phase_saturation_energies, two_phase_specific_volume, two_phase_temperature, two_phase_normalized_energy,
    LocalView, NetworkPoint, evaluate!, state_derivatives!, initial_states, initial_internals, component_outputs!

@testset "512a 3구역 관" begin
    @test_throws ArgumentError ThreeZonePipe2P(internal_fin_ratio=-1)
    @test_throws ArgumentError ThreeZonePipe2P(external_fin_ratio=Inf)
    @test_throws ArgumentError ThreeZonePipe2P(internal_fin_efficiency=1.1)
    @test_throws ArgumentError ThreeZonePipe2P(external_fin_efficiency=-1)
    @test_throws ArgumentError ThreeZonePipe2P(external_coefficient_W_m2K=0)
    @test_throws ArgumentError ThreeZonePipe2P(length_m=-1)
    @test_throws ArgumentError ThreeZonePipe2P(energy_spec=:quality, initial_quality=1.01)
    pressure = 2e5
    pipe = ThreeZonePipe2P(initial_pressure_Pa=pressure, initial_temperature_K=320.0)
    fluid = pipe.pipe.fluid
    liquid = two_phase_initial_energy(fluid, pressure, :temperature, 320.0)
    vapor = two_phase_initial_energy(fluid, pressure, :temperature, 500.0)
    mix = two_phase_initial_energy(fluid, pressure, :quality, 0.3)
    @test_throws DomainError zone_transfer(pipe, fluid.critical_pressure_Pa, mix, mix, 1.0, 400.0)
    for start in (0.0, 0.5, 0.9), finish in (0.0, 0.1, 0.5, 1.0), ratio in (1.0, 2.7, 680.0)
        N = 2048
        integral = 0.0
        for i in 0:N
            x = start + (finish - start) * (i / N)
            weight = i in (0, N) ? 1 : isodd(i) ? 4 : 2
            integral += weight * (1 + (sqrt(ratio) - 1) * x)^0.8
        end
        @test zone_quality_factor(ratio, start, finish) ≈ integral / (3N) rtol=1e-10
    end
    for (u, expected) in ((liquid, (1,0,0)), (mix, (0,1,0)), (vapor, (0,0,1)))
        for rate in (0.0, 0.001, 0.02, 0.1, 1.0)
            normalized = first(two_phase_normalized_energy(fluid, u, pressure))
            temperature = two_phase_temperature(fluid, normalized, pressure)
            power, zones = zone_transfer(pipe, pressure, u, u, rate, temperature)
            @test abs(power) < 1e-8
            @test zones == expected
        end
    end
    # 영유량 열전도와 입구 질량 응답을 따로 확인한다.
    stationary = zone_transfer(pipe, pressure, liquid, liquid, 0.0, 390.0)
    @test stationary[1] ≈ 37.23578933347098 rtol=1e-11
    @test stationary[2] == (1, 0, 0)
    mixture = ThreeZonePipe2P(initial_pressure_Pa=pressure, energy_spec=:quality, initial_quality=0.25)
    @test initial_states(mixture)[3] * 0.05 ≈ 0.2236520196664 rtol=1e-11
    for (start, finish) in ((0.03, 0.8), (0.75, 0.2), (0.15, 0.95))
        density, liquid_share = NuriNetwork.zone_mixture(fluid, pressure, start, finish)
        vl = two_phase_specific_volume(fluid, 0.0, pressure)
        vv = two_phase_specific_volume(fluid, 1.0, pressure)
        @test 0 < liquid_share < 1
        @test density ≈ liquid_share / vl + (1 - liquid_share) / vv
        first_volume = vl + (vv - vl) * start
        last_volume = vl + (vv - vl) * finish
        @test density ≈ log(last_volume / first_volume) / (last_volume - first_volume)
    end
    # 세 구역을 모두 통과하는 가열 및 냉각. 혼합 구간에서 건도 차 1의 잠열을 모두 받는다.
    sat_l, sat_v = two_phase_saturation_energies(fluid, pressure)
    latent = sat_v - sat_l + pressure * (two_phase_specific_volume(fluid, 1.0, pressure) -
        two_phase_specific_volume(fluid, 0.0, pressure))
    saturation = two_phase_temperature(fluid, 0.0, pressure)
    for (start, finish, ambient) in ((liquid, vapor, 530.0), (vapor, liquid, 290.0))
        rate = 0.0002
        power, zones = zone_transfer(pipe, pressure, finish, start, rate, ambient)
        @test all(>(0), zones)
        @test sum(zones) ≈ 1
        @test abs(power) > rate * latent
        @test sign(power) == sign(ambient - saturation)
        @test abs(power) < rate * (latent + 2e6)
    end
    # 두 포트 질량·에너지의 합과 체적 내 에너지 변화율을 대조한다.
    view = LocalView(collect(1:5), 6:12, 1:6, 1:0, 1:3, 1:0)
    states = initial_states(pipe)
    for rate in (-0.1, 0.0, 0.1)
        unknowns = vcat([pressure, liquid, pressure, liquid, 380.0], initial_internals(pipe))
        unknowns[6:12] .= (rate, 100.0, liquid, -rate, -70.0, liquid, 500.0)
        point = NetworkPoint(unknowns, states, Float64[], 0.0)
        residual = zeros(12)
        jacobian = zeros(12,12)
        evaluate!(residual, jacobian, pipe, view, point, nothing)
        @test all(isfinite, jacobian)
        @test all(isfinite, residual)
        @test residual[1:5] ≈ [rate, 100.0, -rate, -70.0, 500.0]
        outputs = zeros(3)
        component_outputs!(outputs, pipe, view, point, nothing)
        @test outputs == [1, 0, 0]
        dx = zeros(6)
        state_derivatives!(dx, pipe, view, point, nothing)
        @test dx[3] == 0
        @test dx[4] == 0
        unknowns[2] += 5000
        unknowns[4] -= 5000
        state_derivatives!(dx, pipe, view, point, nothing)
        @test dx[4] ≈ 5 * 5000 * rate / (states[3] * 0.05)
        @test dx[2] * states[3] * 0.05 ≈ 530.0
    end
end
end

# 512a 혼합물·증기 이동 경계의 해와 야코비안을 독립적으로 검사한다.
module ThreeZoneMovingChecks
using Test, NuriNetwork
using NuriNetwork: zone_vapor_length, two_phase_initial_energy, two_phase_normalized_energy,
    two_phase_specific_volume, two_phase_saturation_energies,
    LocalView, NetworkPoint, evaluate!, state_derivatives!, component_outputs!,
    initial_internals, initial_states
@testset "512a 혼합물·증기 이동 경계" begin
    for cooling in (false, true), ntu in (0.001, 0.7, 2.0, 1000.0), target in (1e-9, 0.07, 1.0, 2.0, 1e6)
        fraction = zone_vapor_length(ntu, target, cooling)
        @test 0 <= fraction <= 1
        if cooling
            @test ntu * fraction ≈ log1p(target * (1 - fraction)) atol=1e-10
        else
            @test -expm1(-ntu * fraction) ≈ target * (1 - fraction) atol=1e-10
        end
    end
    pressure = 2e5
    pipe = ThreeZonePipe2P(initial_pressure_Pa=pressure, initial_temperature_K=500.0)
    fluid = pipe.pipe.fluid
    vapor = two_phase_initial_energy(fluid, pressure, :temperature, 500.0)
    mix = two_phase_initial_energy(fluid, pressure, :quality, 0.5)
    _, saturated = two_phase_saturation_energies(fluid, pressure)
    volume(energy) = two_phase_specific_volume(fluid,
        first(two_phase_normalized_energy(fluid, energy, pressure)), pressure)
    enthalpy(energy) = energy + pressure * volume(energy)
    view = LocalView(collect(1:5), 6:12, 1:6, 1:0, 1:3, 1:0)
    for (start, finish, ambient) in ((mix, vapor, 520.0), (vapor, mix, 310.0))
        for rate in (-0.055, 0.007, 1e-12)
            states = initial_states(pipe)
            states[2] = finish
            states[4] = start
            unknowns = vcat([pressure, start, pressure, finish, ambient], initial_internals(pipe))
            unknowns[6:12] .= (rate, 100.0, start, -rate, -70.0, finish, 500.0)
            point = NetworkPoint(unknowns, states, Float64[], 0.0)
            residual = zeros(12)
            jacobian = zeros(12,12)
            evaluate!(residual, jacobian, pipe, view, point, nothing)
            @test all(isfinite, jacobian)
            @test all(isfinite, residual)
            outputs = zeros(3)
            component_outputs!(outputs, pipe, view, point, nothing)
            @test outputs[1] == 0
            @test all(x -> 0 <= x <= 1, outputs)
            @test sum(outputs) ≈ 1
            # 단열 투영에 쓰이는 구역별 평균 엔탈피와 양 포트 잔차를 독립적으로 검산한다.
            mixed_h = (enthalpy(mix) + enthalpy(saturated)) / 2
            vapor_h = (enthalpy(vapor) + enthalpy(saturated)) / 2
            average_h = outputs[2] * mixed_h + outputs[3] * vapor_h
            mixed_v = (volume(mix) + volume(saturated)) / 2
            vapor_v = (volume(vapor) + volume(saturated)) / 2
            average_v = outputs[2] * mixed_v + outputs[3] * vapor_v
            flux = rate / pipe.pipe.area_m2
            average_total = average_h + (flux * average_v)^2 / 2
            @test residual[8] ≈ enthalpy(start) + (flux * volume(start))^2 / 2 - average_total
            @test residual[11] ≈ enthalpy(finish) + (flux * volume(finish))^2 / 2 - average_total
            dx = zeros(6)
            state_derivatives!(dx, pipe, view, point, nothing)
            @test all(isfinite, dx)
            @test dx[3] == 0
            @test dx[2] * states[3] * 0.05 ≈ 530.0
            if abs(rate) > 1e-6
                for column in (6, 9)
                    step = 1e-5 * abs(rate)
                    left = zeros(12)
                    right = zeros(12)
                    unknowns[column] -= step
                    evaluate!(left, zeros(12, 12), pipe, view, point, nothing)
                    unknowns[column] += 2 * step
                    evaluate!(right, zeros(12, 12), pipe, view, point, nothing)
                    unknowns[column] -= step
                    for row in (6, 9, 12)
                        @test (right[row] - left[row]) / (2 * step) ≈ jacobian[row, column] rtol=1e-5 atol=1e-7
                    end
                end
            end
        end
    end
end
end
