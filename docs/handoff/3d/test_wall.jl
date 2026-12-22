using Test,TOML,LinearAlgebra,SparseArrays
include(joinpath(pwd(),"run.jl"))
const F=NuriIntegrated.F
include("rect_reference.jl")
const dest=mktempdir(pwd();prefix="thermal-",cleanup=false)
path(tag)=joinpath("examples","wallcht3d",tag*".toml")
function solve(tag,name=tag;mutate=identity)
    data=TOML.parsefile(path(tag))
    mutate(data)
    s=F.solve_wallcht3d(path(tag),data)
    NuriIntegrated.save_table(joinpath(dest,name*".toml"),s.checks)
    println(name," state=",s.checks["state"],"  W=",s.thermal.row["heat_input_W"],
        "  Nu=",s.thermal.row["Nu_out"],"  delta K=",s.thermal.row["wall_drop_out_K"])
    flush(stdout)
    return s
end
function verify(s)
    @test s.ok
    @test !s.checks["local_certified"]
    @test length(s.checks["levels"])==3
    r=s.thermal.row
    @test r["thermal_nodes"]>r["fluid_nodes"]
    @test maximum(abs.(s.thermal.qf-s.thermal.qs))<=1e-8*norm(s.thermal.qf)
    @test !iszero(stdspan(s.thermal.qf./s.thermal.sys.inner[s.thermal.sys.strip.ring]))
    for (i,l) in enumerate(s.checks["levels"])
        a=l["thermal"]
        @test a["layers"]==2^i && a["steps"]==24*2^(i-1)
        @test a["max_balance_relative"]<=1e-8
        @test a["max_contact_relative"]<=1e-8
        @test a["max_linear_relative"]<=1e-10
        @test abs(a["enthalpy_change_W"]/a["heat_input_W"]-1)<1e-8
        @test l["reaction_relative"]<1e-8 && l["energy_relative"]<1e-8
        @test l["linear_relative"]<=1e-10
        @test l["wall_slip_m_s"]==0
    end
    @test s.final.row["direct_relative"]<.01
    @test all(isfinite,s.thermal.temperature)
end
stdspan(x)=maximum(x)-minimum(x)
function analytical()
    c=solve("circle")
    verify(c)
    t=c.thermal.row
    refnu=48/11
    refR=log(.006/.005)/(2pi*.6)
    println("circle R ",t["wall_resistance_mK_W"]," ref ",refR," Nu ",t["Nu_developed"]," ref ",refnu)
    @test abs(t["wall_resistance_mK_W"]/refR-1)<.005
    @test abs(t["Nu_developed"]/refnu-1)<.005
    @test abs(t["heat_input_W"]/(.16*50*2pi*.006)-1)<.002
    @test abs(t["bulk_out_K"]-300-t["heat_input_W"]/(4.2e6*c.final.row["flow_m3_s"]))<1e-8
    b=solve("rectangle")
    verify(b)
    ref=[rectangle_reference(n) for n in (2,4,8)]
    for v in ref
        println("FV ",v)
        @test v.error<1e-8
    end
    @test abs(ref[3].Nu/ref[2].Nu-1)<.001
    @test abs(ref[3].R/ref[2].R-1)<.001
    r=b.thermal.row
    @test abs(r["Nu_developed"]/last(ref).Nu-1)<.005
    @test abs(r["wall_resistance_mK_W"]/last(ref).R-1)<.005
    @test abs(r["solid_area_m2"]-44e-6)<1e-14
    @test abs(r["heat_input_W"]-.384)<1e-12
    @test abs(b.final.row["flow_m3_s"]/3.006884488328623e-7-1)<.006
    a=solve("corner")
    verify(a)
    @test abs(a.thermal.row["outer_perimeter_m"]-.056)<1e-12
    @test abs(a.thermal.row["bulk_out_K"]-300-.448/.42)<1e-8
    @test abs(a.thermal.row["heat_input_W"]-.448)<1e-12
    @test a.thermal.row["interface_mean_out_K"]>a.thermal.row["bulk_out_K"]
    @test a.thermal.row["outer_mean_out_K"]>a.thermal.row["interface_mean_out_K"]
    for key in ("Nu_out","Nu_developed","wall_resistance_mK_W")
        val=[l["thermal"][key] for l in a.checks["levels"]]
        println("L order ",key," ",log2(abs((val[2]-val[1])/(val[3]-val[2]))))
    end
    # 단면을 고정하고 축 격자만 바꾼다.
    cfg=F.wall_settings(a.checks["input"])
    offset=F.wall_offset(a.g,cfg.body)
    values=[F.wall_temperature(a.final,a.g,a.f,cfg,offset,8,n).row["Nu_out"] for n in (24,48,96,192)]
    println("fixed cross-section L ",values)
    @test all(diff(abs.(diff(values))).<0)
    @test abs(values[3]/values[4]-1)<.01
    @test abs(values[3]-a.thermal.row["Nu_out"])<1e-10
    flush(stdout)
end

function variations()
    normal=solve("ambient")
    verify(normal)
    hot=solve("ambient","conductive";mutate=d->d["wall"]["conductivity_W_mK"]=1.2)
    thick=solve("ambient","thick";mutate=d->d["wall"]["thickness_m"]=.0015)
    cold=solve("ambient","cooling";mutate=d->begin
        d["external"]["ambient_K"]=290.
        d["fluid"]["pressure_drop_Pa"]=-.16
        d["fluid"]["allow_reverse"]=true
    end)
    for s in (hot,thick,cold)
        verify(s)
    end
    a=normal.thermal.row
    b=hot.thermal.row
    @test b["heat_input_W"]>a["heat_input_W"]
    @test b["wall_drop_out_K"]<a["wall_drop_out_K"]
    @test abs(thick.thermal.row["heat_input_W"]/a["heat_input_W"]-1)>.001
    @test thick.thermal.row["wall_drop_out_K"]>a["wall_drop_out_K"]
    @test maximum(abs.(normal.thermal.temperature.+cold.thermal.temperature.-600))<1e-8
    @test abs(cold.thermal.row["heat_input_W"]+a["heat_input_W"])<1e-8
    @test abs(a["Nu_out"]/cold.thermal.row["Nu_out"]-1)<1e-9
    @test abs(normal.final.row["pressure_drop_Pa"]+cold.final.row["pressure_drop_Pa"])<1e-10
    @test minimum(normal.thermal.temperature)>300 && maximum(normal.thermal.temperature)<310
    @test all(diff([line[2] for line in normal.thermal.history]).>0)
    @test all(diff([line[6] for line in normal.thermal.history]).<0)
end

function invalid_inputs()
    for (label,change) in (
        "missing wall"=>d->delete!(d,"wall"),
        "negative thickness"=>d->d["wall"]["thickness_m"]=-.002,
        "thin"=>d->d["wall"]["thickness_m"]=1e-5,
        "thick"=>d->d["wall"]["thickness_m"]=.007,
        "bad wall k"=>d->d["wall"]["conductivity_W_mK"]=0.,
        "bad fluid k"=>d->d["thermal"]["conductivity_W_mK"]=NaN,
        "double drive"=>d->d["external"]["film_W_m2K"]=10.,
        "equal ambient"=>d->d["external"]=Dict("ambient_K"=>300.,"film_W_m2K"=>100.),
        "zero flux"=>d->d["external"]["inward_W_m2"]=0.,
        "low Pe"=>d->d["thermal"]["conductivity_W_mK"]=10.,
        "reverse without flag"=>d->d["fluid"]["flow_m3_s"]=-1e-7,
        "units"=>d->d["cad"]["length_unit"]="inch")
        d=TOML.parsefile(path("corner"))
        change(d)
        try
            F.solve_wallcht3d(path("corner"),d)
            @test false
        catch e
            println("reject ",label," ",sprint(showerror,e))
            @test e isa ArgumentError
        end
    end
end
@testset "wallcht3d" begin
    @testset "기준해와 격자" analytical()
    @testset "연성과 역방향" variations()
    @testset "거부 입력" invalid_inputs()
end
