# 509a R2026a 물성 센서와 공개 물성식을 같은 압력·온도·건도에서 비교한다.
module WaterPresetReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

const PRESSURES_PA = [101325, 200000, 500000, 1000000, 5000000, 10000000, 70000, 150000, 230000, 460000, 700000, 1200000]
const TEMPERATURES_K = [293.15, 303.15, 313.15, 333.15, 343.15, 353.15, 281.15, 297.15, 322.15, 336.15, 358.15, 368.15]

function water_case(domain, k, solver)
    name = domain == "IL" ? "isothermal_liquid_predefined_properties_il" :
        domain == "TL" ? "thermal_liquid_properties_tl" : "two_phase_fluid_predefined_properties_2p"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name * ".toml"))
    net = only(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    preset = parts["properties"]
    reservoir = parts["reservoir"]
    slot = mod1(k, 12)
    temperature = TEMPERATURES_K[slot]
    reservoir["reservoir_pressure"] = PRESSURES_PA[slot]
    if domain != "2P"
        preset["air_fraction"] = k <= 12 ? 0.005 : 0.0
    end
    if k > 24
        reservoir["reservoir_pressure"] = 65000 + 25000 * slot^2
        temperature = domain == "2P" ? 510 + 12 * slot : 278.15 + 6 * slot
        if domain != "2P"
            preset["air_fraction"] = 0.01
            preset["air_dissolution_model"] = true
        end
    end
    if domain == "IL"
        preset["T"] = temperature
        if k > 24
            preset["polytropic_index"] = 1.4
            preset["derate_coeff"] = 1.25
        elseif slot == 12
            preset["p_atm"] = 200000.0
        end
    elseif domain == "TL"
        reservoir["reservoir_temperature"] = temperature
    elseif k <= 12
        reservoir["reservoir_quality"] = (k-1) / 11
    else
        delete!(reservoir, "reservoir_quality")
        reservoir["energy_spec"] = "temperature"
        reservoir["reservoir_temperature"] = temperature
    end
    return case
end

# 서로 다른 물성 표준과 격자에 대한 상대 편차다. 시계열 정지 오차와 항등식은 따로 검사한다.
# 등온 체적 탄성 계수와 2상 밀도·비체적 0.5%, 2상 점도·Pr 1%, 나머지 0.1%.
function material_limit(domain, signal)
    if domain == "2P"
        if signal in ("mu_Pa_s","nu_m2_s","Pr")
            return 0.01
        elseif signal in ("rho_kg_m3","v_m3_kg")
            return 0.005
        end
    elseif domain == "IL" && signal == "bulk_Pa"
        return 0.005
    end
    return 0.001
end

function compare(domain, k, solver)
    result = run_case(water_case(domain, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_water_presets_$(domain)_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (length(signals), 101)
    @test size(ref) == (length(signals)+1, 101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        error = maximum(abs, y[i,:] - expected)
        scale = maximum(abs, expected)
        ratio = error / scale
        println("WATER $domain $solver $k $signal simscape=$ratio absolute=$error")
        if signal == "air"
            @test error < 1e-12
        elseif signal in ("TsL_K","TsV_K") || (signal == "temperature_K" && k <= 12)
            @test error < 0.1
        elseif signal == "temperature_K"
            @test error < 1e-9
        else
            @test ratio < material_limit(domain, signal)
        end
        @test maximum(abs, expected .- first(expected)) <= 1e-12 * scale
        @test maximum(abs, y[i,:] .- y[i,1]) <= 1e-12 * scale
    end
    if domain == "2P"
        @test maximum(abs, y[3,:] .* y[4,:] .- 1) < 1e-12
        @test maximum(abs, y[6,:] ./ (y[3,:] .* y[7,:]) .- 1) < 1e-12
        @test maximum(abs, y[10,:] - y[11,:]) < 1e-8
        if k <= 12
            @test maximum(abs, y[1,:] - y[10,:]) < 1e-8
        end
    elseif domain == "IL"
        @test maximum(abs, y[4,:] ./ (y[1,:] .* y[5,:]) .- 1) < 1e-12
    else
        # TL은 표에서 보간한 μ와 ν를 각각 읽으므로 ρν가 μ와 정확히 일치하지 않는다.
        @test maximum(abs, y[4,:] ./ (y[2,:] .* y[5,:]) .- 1) < 0.001
    end
end

@testset "509a 물성 원천" begin
    for solver in ("dense","sparse"), domain in ("IL","TL","2P"), k in 1:36
        @testset "$domain $solver $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
