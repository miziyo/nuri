# 저장된 수치만 읽는 비교 시험. 솔버나 외삽 함수를 호출하지 않는다.
using Test, TOML

function read_reference(folder)
    values = Dict{Tuple{Float64,Int,Int},Float64}()
    for line in readlines(joinpath(folder,"reference.csv"))[2:end]
        parts = split(line,',')
        key = (parse(Float64,parts[1]),parse(Int,parts[2]),parse(Int,parts[4]))
        values[key] = parse(Float64,parts[5])
        @test parse(Float64,parts[8])<1e-8
    end
    @test length(values)==32
    return values
end

function compare_robin(folder,table,tag,wall_k)
    value(n,steps) = table[(wall_k,n,steps)]
    changes(data) = log2.(abs.(diff(data)[1:2]./diff(data)[2:3]))
    spatial = [value(n,384) for n in (2,4,8,16)]
    axial = [value(16,steps) for steps in (48,96,192,384)]
    println(tag," FV order cross=",changes(spatial)," axial=",changes(axial))
    @test all(changes(spatial).>1.5)
    @test all(changes(axial).>0.9)
    # FV 단면은 관측 2차, 축은 후진 오일러 1차. 원시 최세격자와 극한 추정 모두 대조한다.
    refined(steps) = (4value(16,steps)-value(8,steps))/3
    limit = 2refined(384)-refined(192)
    solution = TOML.parsefile(joinpath(folder,tag*".toml"))
    fine = last(solution["levels"])["thermal"]
    same_grid = fine["outlet_external_W_m"]
    @test abs(same_grid/value(16,96)-1)<0.001
    println(tag," FV raw=",last(axial)," FV limit=",limit," FV96=",value(16,96))
    for side in ("fluid","solid")
        raw = fine["gradient_"*side*"_W_m"]
        base = fine["projected_"*side*"_W_m"]
        estimate = solution["gradient_extrapolation"][side]["estimate_W_m"]
        for reference in (last(axial),limit)
            println(tag," ",side," vs ",reference," percentages direct, projected, extrapolated ",
                    100 .* ([raw,base,estimate]./reference.-1))
            @test abs(estimate-reference)<abs(base-reference)
        end
        println(tag," ",side," matched96 projected_pct=",100*(base/value(16,96)-1))
    end
end

function check_fixed(folder)
    records = readlines(joinpath(folder,"sensitivity.csv"))[2:end]
    @test length(records)==19
    for tag in ("circle","conductive","ambient")
        fixed = [split(line,',') for line in records if startswith(line,tag*",fixed96,")]
        @test length(fixed)==3
        reference = parse(Float64,last(fixed)[6])
        for column in (9,11)
            values = [parse(Float64,row[column]) for row in fixed]
            estimate = 2values[3]-values[2]
            println(tag," column=",column," fixed96 vs exterior [%] ",
                    100 .* ([values...,estimate]./reference.-1))
        end
    end
end

function compare_all(folder)
    open(joinpath(folder,"comparison.csv"),"w") do io
        println(io,"case,side,reference_fine_W_m,raw_W_m,level1_W_m,level2_W_m,level3_W_m,estimate_W_m,old_vs_fine_pct,estimate_vs_fine_pct,contracting")
        for tag in ("circle","rectangle","corner","ambient","conductive","cooling","thick")
            data = TOML.parsefile(joinpath(folder,"cases",tag*".toml"))
            levels = [item["thermal"] for item in data["levels"]]
            @test length(levels)==3
            @test !data["local_certified"]
            reference = levels[3]["outlet_external_W_m"]
            for side in ("fluid","solid")
                raw = levels[3]["gradient_"*side*"_W_m"]
                values = [item["projected_"*side*"_W_m"] for item in levels]
                projected = last(values)
                item = data["gradient_extrapolation"][side]
                estimate = item["estimate_W_m"]
                @test estimate ≈ 2projected-values[2]
                @test all(row["max_balance_relative"]<=1e-8 for row in levels)
                @test all(row["max_contact_relative"]<=1e-8 for row in levels)
                if tag=="circle" || tag=="conductive"
                    @test abs(estimate-reference)<abs(projected-reference)
                end
                println(io,join((tag,side,reference,raw,values...,estimate,100*(projected/reference-1),
                    100*(estimate/reference-1),item["monotone_contracting"]),","))
            end
        end
    end
end

@testset "기울기 진단 독립 대조" begin
    folder = only(ARGS)
    table = read_reference(folder)
    compare_robin(folder,table,"conductive",1.2)
    compare_robin(folder,table,"ambient",0.6)
    check_fixed(folder)
    compare_all(folder)
end
