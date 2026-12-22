# 509d 신호로 외기 상태를 지정한 냉각탑을 R2026a와 비교한다.
# 1, 6번의 열전달 단위수로 저유량 전이를 추정했다. 나머지 64개 조건은 독립 비교다.
# 시간 1e-12초, 수조와 유로 상대 1e-6, 외기 물성에 의존하는 Q, E는 상대 1e-3이다.
module CoolingTowerReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function tower_case(k,solver)
    path = joinpath(@__DIR__,"..","..","examples","lib_fluid_systems","cooling_tower_tl_ma.toml")
    case = load_case(path)
    blocks = case.params["block"]
    net = last(blocks)
    net["linear_solver"] = solver
    parts = Dict(c["name"]=>c for c in net["component"])
    tower = parts["tower"]
    rates = [42.7,42.7,36.0]
    pressure = 101325.0
    inlet = 308.15
    dry = 307.43
    humidity = 0.0167
    if k in (2,11,12,19,24,30,36,38,44,48)
        tower["arrangement"] = "cross"
    end
    if k == 3
        rates[1] = 30
    elseif k == 4
        dry,humidity = 300.15,0.009
    elseif k == 5
        rates[2] = 35
    elseif k == 6
        rates[3] = 20
    elseif k == 7
        rates[3] = 47
    elseif k == 8
        inlet = 314.15
    elseif k == 9
        inlet = 305.15
    elseif k == 10
        pressure = 94000.0
    elseif k == 11
        pressure = 107000.0
        rates[3] = 24
    elseif k == 12
        rates[1] = 48
        inlet,humidity = 311.15,0.014
    elseif k == 13
        tower["basin_area_m2"] = 4.5
    elseif k == 14
        tower["initial_level_m"] = 0.3
        tower["gravity_m_s2"] = 9.7
    elseif k == 15
        tower["area_a_m2"] = 0.02
        tower["area_b_m2"] = 0.02
    elseif k == 16
        tower["drift"] = 0.004
    elseif k == 17
        tower["makeup_K"] = 295.15
    elseif k in (18,19)
        tower["initial_temperature_K"] = k == 18 ? 299.15 : 306.15
    elseif k == 20
        tower["nominal_water_in_K"] = 309.15
        tower["nominal_water_out_K"] = 303.65
    elseif k == 21
        tower["nominal_water_out_K"] = 304.15
    elseif k == 22
        tower["nominal_water_rate"] = 38.0
    elseif k == 23
        tower["nominal_air_rate"] = 42.0
    elseif k == 24
        tower["nominal_air_rate"] = 45.0
        tower["nominal_water_out_K"] = 304.15
    elseif k == 25
        tower["nominal_specific_humidity"] = 0.014
    elseif k == 26
        tower["nominal_dry_bulb_K"] = 304.15
    elseif k == 27
        tower["nominal_pressure_Pa"] = 97000.0
    elseif k == 28
        tower["nominal_pressure_Pa"] = 108000.0
        tower["nominal_specific_humidity"] = 0.012
    elseif k == 29
        rates .= (28,27,15)
        dry,humidity = 299.15,0.013
    elseif k == 30
        rates .= (40,45,52)
        inlet = 312.0
    elseif k == 31
        rates[1] = 20
        humidity = 0.007
    elseif k == 32
        dry,humidity = 315.0,0.020
    elseif k in (33,34)
        tower["air_flow"] = "volume"
        rates[3] = k == 33 ? 30.0 : 25.0
        if k == 34
            pressure,dry,humidity = 98000.0,303.15,0.01
        end
    elseif k == 35
        tower["nominal_water_flow"] = "volume"
        tower["nominal_water_rate"] = 154.0/3600
    elseif k == 36
        tower["nominal_air_flow"] = "volume"
        tower["nominal_air_rate"] = 30.0
    elseif k in (37,38)
        tower["humidity"] = "relative_humidity"
        humidity = k == 37 ? 0.45 : 0.60
    elseif k == 39
        tower["humidity"] = "mole_fraction"
        humidity = 0.025
    elseif k == 40
        tower["humidity"] = "humidity_ratio"
        humidity = 0.013
    elseif k in (41,42)
        tower["humidity"] = "wet_bulb_temperature"
        humidity = k == 41 ? 298.71 : 296.15
        if k == 42
            dry = 305.15
        end
    elseif k in (43,44,45)
        tower["air_flow"] = "fan_power"
        rates[3] = (7500.0,3000.0,9000.0)[k-42]
        if k == 45
            dry,pressure = 305.15,95000.0
        end
    elseif k == 46
        rates[3] = 12.0
        inlet = 313.15
    elseif k == 47
        tower["drift"] = 0.007
        tower["makeup_K"] = 291.15
        tower["basin_area_m2"] = 5.0
        rates[1:2] .= (32,31)
    elseif k == 48
        tower["nominal_water_rate"] = 34.0
        tower["nominal_air_rate"] = 40.0
        tower["nominal_water_out_K"] = 303.95
        rates .= (35,33,28)
        inlet = 310.15
    elseif k in (49,50)
        tower["air_flow"] = "fan_power"
        rates[3],pressure,dry,humidity = k == 49 ? (6200,108000,312.15,0.011) : (4800,90000,298.15,0.014)
    elseif k in 51:54
        rates[3] = (8,6,4,1)[k-50]
    elseif k in 55:60
        tower["automatic_makeup"] = false
        volume = (0.0,0.0002,0.0008,0.0006,0.0004,0.0003)[k-54]
        temperature = (290,300,305,292,290,285)[k-54]
        for (j,label,setting) in ((7,"makeup",volume),(8,"make_temp",temperature))
            insert!(blocks,j,Dict("name"=>label,"type"=>"constant","value"=>setting))
            push!(case.params["connection"],Dict("from"=>label*":1","to"=>"net:$j"))
        end
        if k == 58
            rates[2] = 45
            tower["drift"] = 0.003
        elseif k == 59
            rates[1:2] .= (36,38)
            dry,humidity = 300.0,0.013
        elseif k == 60
            rates[3] = 24
            tower["arrangement"] = "cross"
        end
    elseif k in 61:66
        rates[3] = (1,2,5,10,2.5,4.5)[k-60]
        dry = (294.15,300,310,313.15,290,308.15)[k-60]
        humidity = (0.009,0.012,0.020,0.025,0.003,0.015)[k-60]
        pressure = (97000,101325,103000,97000,108000,101325)[k-60]
    end
    for (j,value) in enumerate((rates...,pressure,dry,humidity))
        blocks[j]["value"] = value
    end
    tower["initial_pressure_Pa"] = pressure
    parts["hot"]["reservoir_temperature"] = inlet
    parts["cold"]["reservoir_temperature"] = inlet
    return case
end

function compare(k,solver)
    result = run_case(tower_case(k,solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_cooling_tower_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__),"data",file))
    signals = split(first(rows),',')[2:end]
    ref = reduce(hcat, (parse.(Float64,split(row,',')) for row in rows[2:end]))
    count = k in 55:60 ? 11 : 10
    @test size(y) == (count,101)
    @test size(ref) == (count+1,101)
    @test maximum(abs,result.t-ref[1,:]) < 1e-12
    for (i,signal) in enumerate(signals)
        expected = ref[i+1,:]
        error = maximum(abs,y[i,:]-expected)
        ratio = error/maximum(abs,expected)
        if i in (9,10)
            # 신호 입력 모드에서 외기 물성표는 교체할 수 없다. 공개 표로 계산한 냉각·증발량을 구분한다.
            println("TOWER $solver $k $signal property=$ratio")
            @test ratio < 1e-3
        else
            println("TOWER $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
end

@testset "509d 냉각탑" begin
    for solver in ("dense","sparse"), k in 1:66
        @testset "$solver $k" begin
            compare(k,solver)
        end
        flush(stdout)
    end
end

end
