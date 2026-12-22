# 초기 건도 0.35. 293.15 K에서 얻은 계수를 보존한 채 물의 초기 온도와 저장조만 바꾼다.
using Test
using NuriNetwork
using NuriSystem
using NuriCore: load_case, run_case

function water_prediction(temperature, solver)
    path = abspath("examples", "lib_fluid_systems", "plate_condenser_mixed.toml")
    model = load_case(path)
    network = only(model.params["block"])
    network["linear_solver"] = solver
    parts = network["component"]
    for port in 1:2
        parts[port]["reservoir_temperature"] = Float64(temperature)
    end
    last(parts)["side_1"]["initial_temperature_K"] = Float64(temperature)
    return run_case(model)
end

function water_data(temperature, stride)
    file = "water_$(temperature)_$(stride).csv"
    lines = readlines(joinpath(@__DIR__, file))[2:end]
    values = reduce(hcat, (parse.(Float64, split(line, ',')) for line in lines))
    @test size(values) == (19, 101)
    @test all(isfinite, values)
    @test values[18, 1] ≈ temperature
    return values
end

function initial_mass(temperature)
    path = abspath("examples", "lib_fluid_systems", "plate_condenser_mixed.toml")
    part = last(only(load_case(path).params["block"])["component"])
    model = PlateCondenserEvaporatorTL2P(
        side_1=(initial_temperature_K=Float64(temperature),),
        side_2=(energy_spec=:quality, initial_quality=0.35),
        mixed_storage=part["mixed_storage"])
    geometry = NuriNetwork.phase_plate_law(model).geometry
    return NuriNetwork.initial_states(model)[5] * geometry.flow_area_m2 * geometry.length_m
end

@testset "510a 건도 0.35의 물 온도 변경" begin
    for temperature in (280, 320, 350)
        dense = water_prediction(temperature, "dense")
        sparse = water_prediction(temperature, "sparse")
        heat = dense.outputs["net"]
        @test heat ≈ sparse.outputs["net"] rtol=1e-9
        @test maximum(abs, heat[1, :] + heat[2, :]) < 1e-10
        previous = nothing
        for stride in (10, 20)
            reference = water_data(temperature, stride)
            @test maximum(abs, dense.t - reference[1, :]) < 1e-12
            predicted_mass = initial_mass(temperature)
            mass_error = abs(predicted_mass / reference[3, 1] - 1)
            println("TL=", temperature, " K initial_kg=", predicted_mass,
                " measured_kg=", reference[3, 1], " mass_rel=", mass_error)
            @test isfinite(mass_error)
            expected = reference[[19, 16], :]
            relative = maximum(abs, heat - expected) / maximum(abs, expected)
            println("TL=", temperature, " K stride=", stride, " heat_rel=", relative)
            @test relative < 1e-7
            if !isnothing(previous)
                change = maximum(abs, previous - expected) / maximum(abs, expected)
                println("TL=", temperature, " K reference_change=", change)
                @test change < 1e-7
            end
            previous = expected
        end
    end
end
