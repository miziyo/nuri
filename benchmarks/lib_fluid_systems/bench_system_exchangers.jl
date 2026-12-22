# 508c 두 유로의 질량·에너지 유량, 절점 온도와 벽 열유량의 시간 이력을 비교한다.
module SystemExchangerReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function rated_case(domain, k, solver)
    second_liquid = domain == "TLTL"
    first_liquid = domain != "GG"
    suffix = first_liquid ? (second_liquid ? "tl_tl" : "tl_g") : "g_g"
    name = "system_level_heat_exchanger_" * suffix * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    net = last(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    item = parts["exchanger"]
    first_spec, second_spec = item["side_1"], item["side_2"]
    pressure = [201000.0,200000,150000,150600]
    temperature = [341.0,330,291,303]
    drop = [first_liquid ? 10000.0 : 1000.0, second_liquid ? 10000.0 : 1000.0]
    pin = [101325.0,101325.0]
    inlet = [333.15,293.15]
    nominal = k in (1,2,3,4,14,16,18,20,22,24)
    if k in (14,15)
        reverse!(inlet)
        item["power_W"] = -1000.0
    elseif k in (16,17)
        first_spec["nominal_mass_kg_s"] = 0.21
        second_spec["nominal_mass_kg_s"] = 0.16
        drop .*= (0.4,1.5)
        pin .= (230000,170000)
        inlet .= (348,296)
        item["power_W"] = 2300.0
    elseif k in (18,19)
        item["outlet_1_K"] = 329.15
    elseif k in (20,21)
        first_spec["coefficients"] = [0.023,0.65,0.38]
        second_spec["coefficients"] = [0.018,0.72,0.33]
    elseif k in (22,23,24)
        item["wall_mass_kg"] = 0.2
        item["wall_specific_heat_J_kgK"] = 600.0
        if k == 23
            item["initial_wall_K"] = 302.0
        end
    end
    if k in (2,11)
        item["arrangement"] = "parallel"
    elseif k in (3,12)
        item["arrangement"] = "cross"
    end
    if nominal && k ∉ (4,24)
        pressure .= (pin[1],pin[1]-drop[1],pin[2]-drop[2],pin[2])
        temperature .= (inlet[1],inlet[1]-6,inlet[2]+6,inlet[2])
        if k == 2
            reverse!(pressure, 3, 4)
            reverse!(temperature, 3, 4)
        end
    end
    if k in (6,8)
        reverse!(pressure, 1, 2)
    end
    if k in (7,8)
        reverse!(pressure, 3, 4)
    elseif k == 9
        first_spec["initial_temperature_K"] = 289.0
        second_spec["initial_temperature_K"] = 340.0
    elseif k == 10
        pressure[1] = pressure[2] + 40
        pressure[3] = pressure[4] + 60
    elseif k == 13
        pressure[1] = pressure[2] + 3400
        pressure[3] = pressure[4] + 4200
    end
    if k >= 25
        item["wall_mass_kg"] = 0.2
        item["wall_specific_heat_J_kgK"] = 600.0
        item["initial_wall_K"] = 302.0
        if k in (25,32)
            first_spec["area_a_m2"] = 0.004
            first_spec["area_b_m2"] = 0.007
            second_spec["area_a_m2"] = 0.018
            second_spec["area_b_m2"] = 0.014
        elseif k == 26
            first_spec["area_a_m2"] = 0.004
            first_spec["area_b_m2"] = 0.004
            second_spec["area_a_m2"] = 0.018
            second_spec["area_b_m2"] = 0.018
        elseif k == 27
            first_spec["volume_m3"] = first_liquid ? 0.007 : 0.014
        elseif k == 28
            pressure[1] = pressure[2]
            pressure[3] = pressure[4]
        elseif k == 29
            pressure[2] = pressure[1]-0.05
            pressure[4] = pressure[3]-0.05
        elseif k == 30
            pressure[2] = pressure[1]+0.001
            pressure[4] = pressure[3]+0.001
        end
        if k in (28,29)
            first_spec["initial_temperature_K"] = 330.0
            second_spec["initial_temperature_K"] = 290.0
        elseif k in (31,32)
            first_spec["initial_temperature_K"] = 295.0
            second_spec["initial_temperature_K"] = 345.0
        end
    end
    for (i, spec) in enumerate((first_spec,second_spec))
        if nominal
            delete!(spec,"initial_pressure_Pa")
            delete!(spec,"initial_temperature_K")
        else
            spec["initial_pressure_Pa"] = (pressure[2*i-1]+pressure[2*i])/2
        end
        spec["nominal_inlet_Pa"] = pin[i]
        spec["nominal_inlet_K"] = inlet[i]
        spec["nominal_drop_Pa"] = drop[i]
    end
    for (i, port) in enumerate(("a1","b1","a2","b2"))
        part = parts["source_" * port]
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperature[i]
    end
    return case
end

function compare(domain, k, solver)
    result = run_case(rated_case(domain, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_system_exchangers_$(domain)_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (14,101)
    @test size(ref) == (15,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        error = maximum(abs, y[i,:] - expected)
        scale = maximum(abs, expected)
        # 추가한 영유량·미소 압력차 회로는 508b와 같은 절대 기준도 기록한다.
        if k >= 25 && startswith(signal, "m_") && scale < 1e-3
            println("RATED $domain $solver $k $signal kg_s=$error")
            @test error < 1e-9
        elseif k >= 25 && (startswith(signal, "phi") || startswith(signal, "Q")) && scale < 100
            println("RATED $domain $solver $k $signal W=$error")
            @test error < 1e-4
        else
            ratio = error / scale
            println("RATED $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k <= 21
        @test maximum(abs, y[13,:]+y[14,:]) < 1e-7
    end
end

@testset "508c 정격 성능 열교환기" begin
    for solver in ("dense","sparse"), domain in ("GG","TLTL","TLG"), k in 1:32
        @testset "$domain $solver $k" begin
            compare(domain,k,solver)
        end
        flush(stdout)
    end
end

end
