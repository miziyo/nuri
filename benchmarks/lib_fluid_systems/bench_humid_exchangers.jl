# 509b 습공기 열교환기의 질량·에너지·수증기·온도와 열량 및 응결량을 대조한다.
module HumidExchangerReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function rated_case(domain, k, solver)
    first_liquid = domain == "TLMA"
    suffix = first_liquid ? "tl_ma" : "ma_ma"
    name = "system_level_heat_exchanger_" * suffix * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    net = last(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    item = parts["exchanger"]
    first_spec, second_spec = item["side_1"], item["side_2"]
    pressure = [201000.0,200000,150000,150600]
    temperature = [341.0,330,291,303]
    drop = [first_liquid ? 10000.0 : 1000.0, 1000.0]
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
        if first_liquid
            item["outlet_1_K"] = 329.15
        else
            reverse!(inlet)
            item["outlet_1_K"] = 297.15
        end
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
    humidity = [0.001,0.003]
    if k in (11,12)
        humidity .= (0.004,0.002)
    elseif k == 25
        humidity .= (0.014,0.006)
    elseif k == 26
        humidity .= (0.001,0.005)
        first_spec["initial_temperature_K"] = 340.0
        second_spec["initial_temperature_K"] = 295.0
    elseif k >= 33
        humidity .= (0.001,0.012)
        first_spec["initial_temperature_K"] = 276.0
        second_spec["initial_temperature_K"] = 306.0
        temperature .= (278,280,303,310)
        if k <= 36
            first_spec["initial_temperature_K"] = 315.0
            second_spec["initial_temperature_K"] = 315.0
            humidity .= (0.016,0.012)
            temperature .= (337,332,302,310)
            item["wall_mass_kg"] = 0.3
            item["wall_specific_heat_J_kgK"] = 510.0
            item["initial_wall_K"] = 287.0
            if k in (35,36)
                item["arrangement"] = "cross"
            end
        elseif k >= 39
            first_spec["initial_temperature_K"] = 277.0
            second_spec["initial_temperature_K"] = 298.0
        end
        if iseven(k)
            reverse!(pressure,1,2)
            reverse!(pressure,3,4)
        end
    elseif k >= 27
        humidity .= (0.016,0.012)
        first_spec["initial_temperature_K"] = 315.0
        second_spec["initial_temperature_K"] = 315.0
        temperature[3:4] .= (300,310)
        if k in (27,28)
            item["wall_mass_kg"] = 0.2
            item["wall_specific_heat_J_kgK"] = 600.0
            item["initial_wall_K"] = 288.0+5*(k-27)
        elseif k in (29,30)
            first_spec["initial_temperature_K"] = 289.0
            humidity[1] = 0.001
            temperature[1:2] .= (293,295)
        else
            first_spec["initial_temperature_K"] = 350.0
        end
        if k in (30,32)
            reverse!(pressure,1,2)
            reverse!(pressure,3,4)
        end
    end
    for (i, spec) in enumerate((first_spec,second_spec))
        if i == 2 || !first_liquid
            spec["nominal_specific_humidity"] = humidity[i]
        end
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
        if i >= 3 || !first_liquid
            part["humidity"] = humidity[cld(i,2)] * (31 <= k <= 36 ? 0.35 : 1.0)
        end
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperature[i]
    end
    return case
end

function compare(domain, k, solver)
    result = run_case(rated_case(domain, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_humid_exchangers_$(domain)_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    count = domain == "MAMA" ? 20 : 17
    @test size(y) == (count,101)
    @test size(ref) == (count+1,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        error = maximum(abs, y[i,:] - expected)
        scale = maximum(abs, expected)
        if startswith(signal, "W") && scale < 1e-7
            println("HUMID $domain $solver $k $signal kg_s=$error")
            @test error < 1e-10
        else
            ratio = error / scale
            println("HUMID $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k ∉ (22,23,24,27,28,33,34,35,36)
        q = domain == "MAMA" ? 17 : 15
        @test maximum(abs,y[q,:]+y[q+1,:]) < 1e-7
    end
end

@testset "509b 습공기 정격 열교환기" begin
    for solver in ("dense","sparse"), domain in ("MAMA","TLMA"), k in 1:40
        @testset "$domain $solver $k" begin
            compare(domain,k,solver)
        end
        flush(stdout)
    end
end

end
