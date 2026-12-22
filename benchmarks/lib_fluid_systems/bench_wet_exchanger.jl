# 509c 열액체·습공기 유로의 전열, 압력 손실, 응축과 벽의 과도 응답.
module WetExchangerReference
using Test
using NuriCore: load_case, run_case
using NuriNetwork, NuriSystem
using NuriNetwork: physical_network_from_params, solve_network!, NetworkPoint, exchanger_view,
    wet_initial_wall, plate_mass

function wall_temperatures(net)
    block = physical_network_from_params(net)
    state = NuriSystem.initial_state(block)
    work = NuriSystem.simulation_internal_state(block)
    solve_network!(work, block, state, Float64[], 0.0)
    point = NetworkPoint(work.z, state, Float64[], 0.0)
    c, view = last(block.components), last(block.views)
    flows = ntuple(i -> plate_mass(point, exchanger_view(c, view, i)), 2)
    return wet_initial_wall(c, flows...)
end

function wet_case(k, solver)
    name = "heat_exchanger_tl_ma.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    net = last(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(p["name"] => p for p in net["component"])
    item = parts["exchanger"]
    a, b = item["side_1"], item["side_2"]
    pressure = [201000.0,200000,150000,150600]
    temperature = [341.0,330,291,303]
    humidity = 0.003
    if k >= 25
        a["initial_temperature_K"] = 282.0
        b["initial_temperature_K"] = 310.0
        b["initial_specific_humidity"] = 0.013
        temperature .= (278,281,310,315)
        humidity = 0.014
    end
    if k in (2,26)
        item["arrangement"] = "parallel"
    elseif k in (3,27)
        item["arrangement"] = "counter"
    elseif k in (4,28)
        item["cross_flow"] = "mixed_mixed"
    elseif k in (5,29)
        item["cross_flow"] = "unmixed_unmixed"
    elseif k in (6,30)
        item["cross_flow"] = "mixed_unmixed"
    elseif k in (10,32)
        pressure .= (203000,200000,152000,150600)
    elseif k == 11
        pressure .= (200040,200000,150000,150060)
    elseif k == 12
        humidity = 0.006
    elseif k == 13
        a["initial_temperature_K"] = 300.0
        b["initial_temperature_K"] = 315.0
        temperature .= (302,310,332,341)
    elseif k == 14
        pressure[1] = pressure[2]
        pressure[3] = pressure[4]
    elseif k == 15
        pressure[3] = pressure[4]
    elseif k == 16
        pressure[1] = pressure[2]
    elseif k in (17,33)
        item["wall_resistance_K_W"] = 0.001
    elseif k in (18,34)
        a["fouling_K_m2_W"] = 0.0001
        b["fouling_K_m2_W"] = 0.0002
    elseif k in (19,35)
        a["fin_area_m2"] = 0.4
        a["fin_efficiency"] = 0.4
        b["fin_area_m2"] = 1.2
        b["fin_efficiency"] = 0.7
    elseif k in (20,36)
        a["loss_coefficient"] = 20.0
        b["loss_coefficient"] = 5.0
        a["colburn_coefficients"] = [0.03,0.76,0.4]
        b["colburn_coefficients"] = [0.027,0.71,0.35]
    elseif k in (21,37)
        a["volume_m3"] = 0.03
        a["heat_area_m2"] = 1.7
        b["volume_m3"] = 0.075
        b["heat_area_m2"] = 3.5
    elseif k in (22,38)
        a["area_m2"] = 0.008
        b["area_m2"] = 0.015
    end
    if k in (7,9,31)
        reverse!(pressure,1,2)
    end
    if k in (8,9,24,31,40)
        reverse!(pressure,3,4)
    end
    a["initial_pressure_Pa"] = (pressure[1]+pressure[2])/2
    b["initial_pressure_Pa"] = (pressure[3]+pressure[4])/2
    for (i, port) in enumerate(("a1","b1","a2","b2"))
        part = parts["source_" * port]
        if i >= 3
            part["humidity"] = humidity
        end
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperature[i]
    end
    if k in (23,24,39,40)
        item["initial_wall_K"] = wall_temperatures(net)
        item["wall_mass_kg"] = 0.4
        item["wall_specific_heat_J_kgK"] = 600.0
    end
    return case
end

function compare(k,solver)
    result = run_case(wet_case(k,solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_wet_exchanger_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (17,101)
    @test size(ref) == (18,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        error = maximum(abs, y[i,:] - expected)
        scale = maximum(abs, expected)
        if startswith(signal, "m_") && scale < 1e-3
            println("WET $solver $k $signal kg_s=$error")
            @test error < 1e-9
        elseif (startswith(signal,"W") || startswith(signal,"vapor")) && scale < 1e-7
            println("WET $solver $k $signal kg_s=$error")
            @test error < 1e-10
        elseif (startswith(signal,"phi") || startswith(signal,"Q")) && scale < 100
            println("WET $solver $k $signal W=$error")
            @test error < 1e-4
        else
            ratio = error/scale
            println("WET $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k ∉ (23,24,39,40)
        @test maximum(abs,y[15,:]+y[16,:]) < 1e-7
    end
end

@testset "509c 열액체와 습공기 열교환기" begin
    for solver in ("dense","sparse"), k in 1:40
        @testset "$solver $k" begin
            compare(k,solver)
        end
        flush(stdout)
    end
end

end
