using NuriNetwork
using Test

# 입력은 측정한 압력과 두 유로의 출구 온도다. 측정 열량은 오차 비교에만 쓴다.
function mixed_heat(component, pressure_Pa, phase_K, liquid_K)
    phase = component.second
    liquid = component.first
    fluid = phase.fluid
    phase_k = NuriNetwork.two_phase_bilinear_nearest(
        fluid.unorm, fluid.pressures_Pa, fluid.conductivity_W_mK, 1.0, pressure_Pa)
    liquid_k = NuriNetwork.tl_conductivity(liquid.fluid, liquid_K, 101325.0).value
    area_m2 = 4 * phase.area_m2 * phase.length_m / phase.hydraulic_diameter_m
    resistance = component.resistance_K_W + phase.hydraulic_diameter_m / (area_m2 * phase_k)
    resistance += liquid.hydraulic_diameter_m / (area_m2 * liquid_k)
    return (liquid_K - phase_K) / resistance
end

function mixture_rows(folder, quality, stride)
    name = "mixed_$(quality)_$(lpad(stride, 2, '0')).csv"
    rows = readlines(joinpath(folder, name))[2:end]
    return reduce(vcat, [permutedims(parse.(Float64, split(line, ','))) for line in rows])
end

function replay_mixture(folder)
    component = PlateCondenserEvaporatorTL2P()
    fine = mixture_rows(folder, "035", 40)
    for quality in ("020", "035", "050", "080")
        for stride in (quality == "035" ? [1, 10, 20, 40] : [10])
            data = mixture_rows(folder, quality, stride)
            @test size(data) == (101, 19)
            @test all(isfinite, data)
            @test maximum(abs.(data[:, 1] .- (0:100) .* 1e-5)) < 1e-14
            mass_error = maximum(abs.(sum(data[:, 4:6], dims=2)[:, 1] .- data[:, 3]))
            zone_error = maximum(abs.(sum(data[:, 7:9], dims=2) .- 1))
            power_error = maximum(abs.(data[:, 16] .+ data[:, 19]))
            predicted = [mixed_heat(component, row[2], row[17], row[18]) for row in eachrow(data)]
            relative = maximum(abs.((predicted .- data[:, 16]) ./ data[:, 16]))
            @test mass_error < 1e-12
            @test zone_error < 1e-12
            @test power_error < 1e-9
            @test relative < 1e-7
            @test minimum(data[:, 4:9]) >= 0
            if quality == "035" && stride == 1
                # 원래 벤치마크의 시간, 양측 열량, 구역 비율이 같은지 확인한다.
                file = "simscape_lib_fluid_systems_phase_exchange_07_05.csv"
                source = readlines(joinpath("benchmarks", "data", file))
                reference = reduce(vcat, [permutedims(parse.(Float64, split(line, ','))) for line in source])
                @test isapprox(data[:, [1, 19, 16, 7, 8, 9]], reference; rtol=1e-12)
            end
            println("x=", quality, " stride=", stride, " mass_kg=", mass_error,
                " zone=", zone_error, " balance_W=", power_error, " heat_rel=", relative)
            println("mass_change_kg=", data[end, 3:6] - data[1, 3:6],
                " pressure_change_Pa=", data[end, 2] - data[1, 2])
            if quality == "035"
                change = maximum(abs.((data[:, 16] .- fine[:, 16]) ./ fine[:, 16]))
                println("relative_to_0.25us=", change)
            end
        end
    end
end

@testset "판형 혼합물 측정 상태 재입력" begin
    replay_mixture(isempty(ARGS) ? (@__DIR__) : only(ARGS))
end
