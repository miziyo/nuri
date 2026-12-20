# 503i 두 사판과 한 바퀴 범위의 각도 센서를 Simscape·기구학·동력 수지로 대조한다.
module SwashPlateBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function sine_input!(block, amplitude, bias)
    delete!(block, "value")
    block["type"] = "sine_wave"
    block["amplitude"] = amplitude
    block["bias"] = bias
    block["frequency_SI"] = 1.0
    block["phase"] = 0.0
    return nothing
end

function settings(k)
    defaults = (speed=5.3, velocity=0.0015, force=150.0, phase=0.4, position=0.009, friction=50.0,
        offset=0.0, pitch=0.05, arm=0.065)
    if k == 2
        return merge(defaults, (speed=-14.1, velocity=-0.011, force=-220.0, phase=1.3, position=-0.012))
    elseif k == 3
        return merge(defaults, (speed=28.7, velocity=0.0, position=0.0, phase=0.0))
    elseif k == 4
        return merge(defaults, (speed=0.0, force=310.0, offset=0.003, phase=2.2, velocity=0.013))
    elseif k == 5
        return merge(defaults, (speed=-20.5, position=-0.004, velocity=0.0, force=0.0, phase=0.12, friction=9.2))
    elseif k == 6
        return merge(defaults, (phase=0.75, velocity=-0.004, friction=2.0, pitch=0.033, arm=0.085, offset=0.006))
    elseif k == 7
        return merge(defaults, (speed=24.3, phase=0.3))
    elseif k == 8
        return merge(defaults, (speed=-8.3, position=-0.005, phase=0.26, offset=0.011))
    elseif k == 9
        return merge(defaults, (phase=0.62, position=0.0, velocity=0.017, offset=0.008, friction=3.5))
    elseif k == 10
        return merge(defaults, (velocity=0.0, speed=0.0, position=0.002, phase=0.58))
    end
    return defaults
end

function swash_case(domain, k, p)
    legacy = domain == "H"
    file = legacy ? "swash_plate_h.toml" : "swash_plate.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    blocks["speed"]["value"] = p.speed
    blocks["velocity"]["value"] = p.velocity
    blocks["force"]["value"] = p.force
    if k in (7, 8)
        sine_input!(blocks["velocity"], 0.018, 0.002)
    end
    if k in (8, 9)
        sine_input!(blocks["speed"], 18.3, 1.6)
    end
    if k in (6, 9)
        sine_input!(blocks["force"], 230.0, 65.0)
    end
    plate = parts["plate"]
    plate[legacy ? "act_arm" : "actuator_arm"] = p.arm
    plate[legacy ? "pitch_rad" : "pitch_radius"] = p.pitch
    plate[legacy ? "h_off" : "h_offset"] = p.offset
    plate[legacy ? "phase_angle" : "rotor_angle"] = p.phase
    plate[legacy ? "act_init_disp" : "actuator_displacement"] = p.position
    plate["mu_visc"] = p.friction
    parts["angle"]["phase_angle"] = p.phase
    return case
end

function piston(p, angle, position)
    return -p.offset * (hypot(1.0, position / p.arm) - 1) - p.pitch / p.arm * position * cos(angle)
end

# 입력 신호를 해석적으로 적분한 각도와 액추에이터 위치를 사용한다.
function check_power(domain, k, p, time, y)
    angle_error = 0.0
    travel_error = 0.0
    power_error = 0.0
    discrepancy = 0.0
    for (i, t) in enumerate(time)
        wave = sin(2π * t)
        integral = (1 - cos(2π * t)) / (2π)
        omega = k in (8, 9) ? 1.6 + 18.3 * wave : p.speed
        velocity = k in (7, 8) ? 0.002 + 0.018 * wave : p.velocity
        force = k in (6, 9) ? 65.0 + 230.0 * wave : p.force
        angle = p.phase + (k in (8, 9) ? 1.6 * t + 18.3 * integral : p.speed * t)
        position = p.position + (k in (7, 8) ? 0.002 * t + 0.018 * integral : p.velocity * t)
        travel = piston(p, angle, position) - piston(p, p.phase, p.position)
        angle_error = max(angle_error, abs(rem2pi(y[5, i] - angle, RoundNearest)))
        travel_error = max(travel_error, abs(y[4, i] - travel))
        power = y[1, i] * velocity + y[2, i] * omega + force * y[3, i]
        friction = p.friction * (omega * p.pitch)^2
        # 구형 모델에서 A의 오프셋 반력 부호가 달라 생기는 항을 따로 확인한다.
        defect = -2 * force * velocity * p.offset * position / (p.arm * hypot(p.arm, position))
        target = domain == "H" ? friction + defect : friction
        power_error = max(power_error, abs(power - target))
        discrepancy = max(discrepancy, abs(power - friction))
    end
    @test angle_error < 1e-8
    @test travel_error < 1e-9
    @test power_error < 1e-8
    if domain == "H" && p.offset > 0
        @test discrepancy > 1e-4
        println("SWASH_H_OFFSET $k peak_W=$discrepancy")
    else
        @test discrepancy < 1e-8
    end
end

function compare(domain, k, solver)
    p = settings(k)
    case = swash_case(domain, k, p)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_swash_plate_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(reference) == (6, 101)
    @test size(outputs) == (5, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    @test all(v -> 0 <= v < 2π, outputs[5, :])
    for (i, signal) in enumerate(split(rows[1], ',')[2:end])
        expected = reference[i+1, :]
        error = maximum(abs, outputs[i, :] - expected)
        scale = maximum(abs, expected)
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("SWASH $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    check_power(domain, k, p, result.t, outputs)
end

@testset "503i 사판과 각도 센서" begin
    for solver in ("dense", "sparse"), domain in ("IL", "H"), k in 1:10
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
