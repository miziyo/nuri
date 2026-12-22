using Test, TOML
rows(path) = [split(line,',') for line in readlines(path)[2:end]]
pct(value,ref) = 100*(value/ref-1)
order(a,b,c) = log2(abs((a-b)/(b-c)))

function compare(dir,prior)
    fv = Dict((r[1],parse(Int,r[2]),parse(Int,r[5]))=>parse(Float64,r[6]) for r in rows(joinpath(dir,"fv.csv")))
    fem = Dict((r[1],parse(Int,r[2]),parse(Int,r[5]))=>parse.(Float64,r[7:11]) for r in rows(joinpath(dir,"fem.csv")))
    @test length(fv)==45
    @test length(fem)==21
    for ((tag,level,steps),values) in fem
        if tag=="cooling"
            @test values ≈ -fem[("ambient",level,steps)]
        end
        if !isnothing(prior) && steps==24*2^(level-1)
            original = TOML.parsefile(joinpath(prior,tag*".toml"))["levels"][level]["thermal"]
            @test values[2:end] ≈ [original[key] for key in ("outlet_external_W_m","projected_solid_W_m","midwall_W_m","heat_input_W")]
        end
    end
    open(joinpath(dir,"comparison.csv"),"w") do io
        println(io,"case,level,steps,method,value_W_m,external_W_m,vs_external_pct,FV16_same_steps_W_m,vs_FV16_pct,FV_space_limit_W_m,vs_space_limit_pct,FV_joint_limit_W_m,vs_joint_limit_pct")
        for tag in ("ambient","cooling","thick")
            q(n,m) = fv[(tag,n,m)]
            # 단면 2차와 축 1차의 독립 기준 추정. 원시 최세 단면 값도 함께 기록한다.
            spatial(m) = (4q(16,m)-q(8,m))/3
            limit = 2spatial(384)-spatial(192)
            px = order(q(4,384),q(8,384),q(16,384))
            ps = order(q(16,96),q(16,192),q(16,384))
            @test px>1.5
            @test ps>0.9
            println(tag," FV orders=",px,", ",ps," limit=",limit," FV16/384=",q(16,384))
            for level in 1:3, steps in (24,48,96,192)
                key = (tag,level,steps)
                if !haskey(fem,key)
                    continue
                end
                _,external,projection,midwall,_ = fem[key]
                ref = q(16,steps)
                @test abs(q(16,steps)-q(8,steps))<abs(q(8,steps)-q(4,steps))
                # 비교 대상인 최세 단면에서만 관찰한 순위를 검증한다. 솔버 합격 기준과 구분한다.
                if level==3
                    for baseline in (external,ref,spatial(steps))
                        if tag=="thick"
                            @test abs(midwall-baseline)<abs(projection-baseline)
                        else
                            @test abs(projection-baseline)<abs(midwall-baseline)
                        end
                    end
                    # 공동 극한은 축 오차도 포함한다. 두꺼운 벽의 거친 축에서 순위가 역전된다.
                    if tag=="thick" && steps>48
                        @test abs(midwall-limit)<abs(projection-limit)
                    else
                        @test abs(projection-limit)<abs(midwall-limit)
                    end
                end
                for (method,value) in (("projection",projection),("midwall",midwall))
                    errors = pct.(value,[external,ref,spatial(steps),limit])
                    @test all(isfinite,errors)
                    @test sign(value)==sign(ref)
                    println(io,join((tag,level,steps,method,value,external,errors[1],ref,errors[2],
                        spatial(steps),errors[3],limit,errors[4]),","))
                    if level==3 && steps==96
                        println(tag," ",method," percent=",errors)
                    end
                end
            end
        end
    end
end
@testset "외벽 적분과 독립 기준 분리" compare(ARGS[1],length(ARGS)==2 ? ARGS[2] : nothing)
