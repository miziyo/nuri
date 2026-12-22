# x=0.35 좌우의 별도 건도를 3개 간격으로 측정하고 구역 비율과 로그 민감도를 각각 보간한다.
using Test
using NuriNetwork
using NuriSystem
using NuriCore: load_case, run_case

function measured_start(temperature, quality)
    if temperature == 293.15 && quality % 100 == 0
        name = abspath("benchmarks", "data", "simscape_lib_fluid_systems_plate_start_0$(quality ÷ 100).csv")
    elseif temperature == 293.15
        name = "mid_nominal_$(quality).csv"
    elseif quality % 100 == 0
        name = "start_$(temperature)_$(lpad(quality ÷ 100, 3, '0')).csv"
    else
        name = "mid_$(temperature)_$(quality).csv"
    end
    rows = readlines(joinpath(@__DIR__, name))[2:end]
    data = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
    @test size(data) == (19, 7)
    @test data[1, end] ≈ 60e-6
    @test data[18, 1] ≈ temperature
    @test all(iszero, data[9, :])
    change = data[3, end] - data[3, 1]
    @test change > 0
    return [data[7, 1], -log(data[7, end] / data[7, 1]) / change]
end

function water_prediction(temperature, solver, storage)
    path = abspath("examples", "lib_fluid_systems", "plate_condenser_mixed.toml")
    model = load_case(path)
    network = only(model.params["block"])
    network["linear_solver"] = solver
    parts = network["component"]
    for port in 1:2
        parts[port]["reservoir_temperature"] = Float64(temperature)
    end
    last(parts)["side_1"]["initial_temperature_K"] = Float64(temperature)
    last(parts)["mixed_storage"] = storage
    return run_case(model)
end

function water_data(temperature, stride)
    file = "water_$(temperature)_$(stride).csv"
    if temperature == 293.15
        file = abspath("benchmarks", "data", "simscape_lib_fluid_systems_plate_mixed_035_$(stride).csv")
    end
    lines = readlines(joinpath(@__DIR__, file))[2:end]
    values = reduce(hcat, (parse.(Float64, split(line, ',')) for line in lines))
    @test size(values) == (19, 101)
    @test all(isfinite, values)
    @test values[18, 1] ≈ temperature
    return values
end

function initial_mass(temperature, storage)
    model = PlateCondenserEvaporatorTL2P(
        side_1=(initial_temperature_K=Float64(temperature),),
        side_2=(energy_spec=:quality, initial_quality=0.35),
        mixed_storage=storage)
    geometry = NuriNetwork.phase_plate_law(model).geometry
    return NuriNetwork.initial_states(model)[5] * geometry.flow_area_m2 * geometry.length_m
end

# 대칭 평균은 홀수 차수를 없앤다. 간격을 반씩 줄이며 2차와 4차 오차항을 차례로 제거한다.
function extrapolate_start(temperature)
    function midpoint(offset)
        low = measured_start(temperature, 3500 - offset)
        high = measured_start(temperature, 3500 + offset)
        return (low + high) / 2
    end
    coarse = midpoint(100)
    middle = midpoint(50)
    fine = midpoint(25)
    fourth_coarse = (4 * middle - coarse) / 3
    fourth_fine = (4 * fine - middle) / 3
    result = (16 * fourth_fine - fourth_coarse) / 15
    order = log2.(abs.((coarse - middle) ./ (middle - fine)))
    println("TL=", temperature, " K midpoint_orders=", order)
    @test all(isfinite, order)
    return result, (coarse, middle, fine)
end

function storage_inputs(fractions)
    return Dict("liquid" => fractions[1], "vapor" => 0.0,
        "liquid_per_kg" => fractions[2], "vapor_per_kg" => 0.0)
end

@testset "510a 건도 간격에 따른 초기 구역 분율과 저장량 검증" begin
    for temperature in (280, 293.15, 320, 350)
        fractions, estimates = extrapolate_start(temperature)
        storage = storage_inputs(fractions)
        println("TL=", temperature, " K input=", storage)
        dense = water_prediction(temperature, "dense", storage)
        sparse = water_prediction(temperature, "sparse", storage)
        heat = dense.outputs["net"]
        tag = replace(string(temperature), '.' => '_')
        bundled = load_case(joinpath(@__DIR__, "plate_$(tag).toml"))
        @test run_case(bundled).outputs["net"] ≈ heat rtol=1e-10
        @test heat ≈ sparse.outputs["net"] rtol=1e-9
        @test maximum(abs, heat[1, :] + heat[2, :]) < 1e-10
        previous = nothing
        for stride in (temperature == 293.15 ? (10, 20, 40) : (10, 20))
            reference = water_data(temperature, stride)
            @test maximum(abs, dense.t - reference[1, :]) < 1e-12
            predicted_mass = initial_mass(temperature, storage)
            masses = [initial_mass(temperature, storage_inputs(entry)) for entry in estimates]
            gaps = abs.(masses ./ reference[3, 1] .- 1)
            println("initial_mass_rel_at_three_spacings=", gaps)
            @test gaps[1] > gaps[2] > gaps[3]
            mass_error = abs(predicted_mass / reference[3, 1] - 1)
            println("TL=", temperature, " K initial_kg=", predicted_mass,
                " measured_kg=", reference[3, 1], " mass_rel=", mass_error)
            @test isfinite(mass_error)
            @test mass_error < 1e-7
            @test abs(fractions[1] / reference[7, 1] - 1) < 1e-7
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
