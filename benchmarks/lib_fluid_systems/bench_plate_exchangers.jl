# 508b 판형 열교환기. 양쪽 압축성 체적과 전도, 대류, 판의 열용량을 함께 검사한다.
module PlateReference
using Test
using NuriCore: load_case, run_case
using NuriNetwork, NuriSystem
using NuriNetwork: physical_network_from_params, solve_network!, NetworkPoint, exchanger_view,
    plate_initial_wall, plate_mass

function wall_temperatures(net)
    block = physical_network_from_params(net)
    state = NuriSystem.initial_state(block)
    work = NuriSystem.simulation_internal_state(block)
    solve_network!(work, block, state, Float64[], 0.0)
    point = NetworkPoint(work.z, state, Float64[], 0.0)
    c, view = last(block.components), last(block.views)
    flows = ntuple(i -> plate_mass(point, exchanger_view(c, view, i)), 2)
    return plate_initial_wall(c, flows...)
end

function plate_case(k, solver)
    name = "plate_heat_exchanger_tl_tl.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    net = last(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(p["name"] => p for p in net["component"])
    item = parts["exchanger"]
    a, b = item["side_1"], item["side_2"]
    pressure = [201000.0,200000,150000,150600]
    temperature = [341.0,330,291,303]
    if k in (2,4)
        reverse!(pressure, 1, 2)
    end
    if k in (3,4)
        reverse!(pressure, 3, 4)
    elseif k == 5
        temperature .= (286,296,343,338)
    elseif k == 6
        temperature .= 305
        a["initial_temperature_K"] = 305.0
        b["initial_temperature_K"] = 305.0
    elseif 7 <= k <= 11
        pressure[1] = pressure[2] + (0.05,0.5,5,50,500)[k-6]
        pressure[3] = pressure[4] + (0.03,0.3,3,30,300)[k-6]
    elseif k == 12
        pressure[1] = pressure[2]
    elseif k == 13
        pressure[3] = pressure[4]
    elseif k == 14
        pressure[1] = pressure[2]
        pressure[3] = pressure[4]
    elseif k == 15
        item["arrangement"] = "parallel"
    elseif k == 16
        item["thermal_resistance"] = true
        item["thickness_m"] = 0.0012
        item["conductivity_W_mK"] = 10.0
    elseif k == 17
        item["chevron_degrees"] = 43.0
        item["depth_pitch_ratio"] = 0.31
    elseif k == 18
        item["plates"] = 17
        item["width_m"] = 0.35
        item["length_m"] = 0.75
        item["spacing_m"] = 0.003
    elseif k == 19
        a["area_a_m2"] = 0.006
        b["area_b_m2"] = 0.008
        b["manifold_loss"] = 2.3
    elseif k == 20
        item["chevron_degrees"] = 70.0
        item["enlargement"] = 1.38
    elseif k in (21,22,23)
        for (i, side) in enumerate((a,b))
            if k != 22
                side["pressure_loss"] = "constant"
                side["friction_factor"] = 1.1 + 0.2*i
            end
            if k != 21
                side["heat_transfer"] = "colburn"
                side["colburn_coefficients"] = [0.125,0.71,0.34]
            end
        end
    elseif k == 24
        a["fouling_K_m2_W"] = 0.0
        b["fouling_K_m2_W"] = 0.0
    elseif k == 26
        item["thermal_resistance"] = true
        item["density_kg_m3"] = 2700.0
        item["specific_heat_J_kgK"] = 890.0
        item["thickness_m"] = 0.001
    elseif k == 27
        a["initial_temperature_K"] = 294.0
        b["initial_temperature_K"] = 334.0
    elseif k == 28
        pressure[1] = pressure[2] + 12000
        pressure[3] = pressure[4] + 8700
    elseif k >= 29
        pressure[1] = pressure[2]
        pressure[3] = pressure[4]
        if k == 29
            a["area_a_m2"] = 0.004
            a["area_b_m2"] = 0.007
            b["area_a_m2"] = 0.02
            b["area_b_m2"] = 0.014
        elseif k == 30
            item["plates"] = 9
            item["width_m"] = 0.3
            item["length_m"] = 0.18
            item["spacing_m"] = 0.003
        elseif k == 31
            item["plates"] = 49
            item["length_m"] = 1.8
            item["spacing_m"] = 0.007
        elseif k == 33
            item["thermal_resistance"] = true
            item["thickness_m"] = 0.002
            pressure[1] += 0.05
        elseif k == 34
            item["arrangement"] = "parallel"
            pressure[1] += 160
            pressure[3] += 300
        elseif k == 35
            item["plates"] = 19
            item["length_m"] = 0.9
            item["width_m"] = 0.3
            item["chevron_degrees"] = 52.0
            item["depth_pitch_ratio"] = 0.26
            pressure[1] += 450
            pressure[3] += 500
        elseif k == 36
            item["plates"] = 15
            item["length_m"] = 0.27
            item["width_m"] = 0.28
            pressure[1] += 25
            pressure[3] += 32
        end
    end
    for (i, port) in enumerate(("a1","b1","a2","b2"))
        part = parts["source_" * port]
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperature[i]
    end
    a["initial_pressure_Pa"] = (pressure[1]+pressure[2])/2
    b["initial_pressure_Pa"] = (pressure[3]+pressure[4])/2
    if k in (25,26,32,33,34,35)
        item["initial_wall_K"] = wall_temperatures(net)
        item["thermal_mass"] = true
    end
    return case
end

function compare(k, solver)
    result = run_case(plate_case(k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_plate_exchangers_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (14,101)
    @test size(ref) == (15,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        scale = maximum(abs, expected)
        error = maximum(abs, y[i,:] - expected)
        if startswith(signal, "m_") && scale < 1e-3
            println("PLATE $solver $k $signal kg_s=$error")
            @test error < 1e-9
        elseif (startswith(signal, "phi") || startswith(signal,"Q")) && scale < 100
            println("PLATE $solver $k $signal W=$error")
            @test error < 1e-4
        else
            ratio = error / scale
            println("PLATE $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k ∉ (25,26,32,33,34,35)
        @test maximum(abs, y[13,:]+y[14,:]) < 1e-7
    end
end

@testset "508b 판형 열교환기" begin
    for solver in ("dense","sparse"), k in 1:36
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
