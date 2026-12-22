using Test, TOML, LinearAlgebra, SHA
include(joinpath(pwd(),"run.jl"))
include(joinpath(pwd(),"profile_examples.jl"))
const F = NuriIntegrated.F
const G = ProfileExamples
const tmp = mktempdir(pwd();prefix="validation-",cleanup=false)
const records = mkdir(joinpath(tmp,"records"))
const samples = joinpath(pwd(),"examples","profile3d")
const probe = joinpath(samples,"ellipse.toml")
const ref = TOML.parsefile(probe)
function runone(tag,path,d=TOML.parsefile(path))
    result = F.solve_profile3d(path,d)
    NuriIntegrated.save_table(joinpath(records,tag*".toml"),result.checks)
    return result
end
function reject(action,name)
    try
        action()
    catch err
        println("reject ",name," ",sprint(showerror,err))
        @test err isa ArgumentError
        return
    end
    println("unexpected success ",name)
    @test false
end
function closedform(kind)
    # G/μ=1000, a와 b는 반폭이다. 직사각형은 홀수항 급수 해.
    if kind in ("circle","ellipse")
        a,b = kind=="circle" ? (.005,.005) : (.006,.004)
        center = 1000*a^2*b^2/(2*(a^2+b^2))
        return (pi*a*b*center/2,center)
    end
    a,b = kind=="square" ? (.005,.005) : (.006,.004)
    correction = sum(tanh(n*pi*a/(2b))/n^5 for n in 1:2:999)
    flux = 1000*4a*b^3/3*(1-192b/(pi^5*a)*correction)
    center = 1000*16b^2/pi^3*sum((-1)^((n-1)÷2)*(1-sech(n*pi*a/(2b)))/n^3 for n in 1:2:999)
    return flux,center
end
function validation()
    G.examples(tmp)
    for name in readdir(samples)
        @test read(joinpath(tmp,name))==read(joinpath(samples,name))
    end
    @test_throws ErrorException G.create(tmp,"ellipse","ellipse")
    println("case n cells Q u_center Q_rel center_rel area_rel force_rel work_rel grad_rel")
    for kind in ("circle","ellipse","rectangle","square")
        flux,center = closedform(kind)
        println("reference ",kind," ",flux," ",center)
        curve = kind in ("circle","ellipse")
        err = Float64[]
        for n in (curve ? [24,48,64,96] : [4])
            tag = kind*string(n)
            path = G.create(tmp,tag,kind,n)
            result = runone(tag,path)
            @test result.ok
            levels = result.checks["levels"]
            @test result.checks["observed_order"]>1.45
            exactarea = curve ? pi*(kind=="circle" ? 25e-6 : 24e-6) : (kind=="square" ? 1.e-4 : 96e-6)
            ratio = result.g.area/exactarea
            @test abs(ratio-(curve ? n*sinpi(2/n)/(2pi) : 1.))<1.e-12
            for row in levels
                q,u = row["flow_m3_s"],row["centroid_m_s"]
                println(join((kind,n,row["cells"],q,u,q/flux-1,u/center-1,ratio-1,row["force_relative"],row["work_relative"],row["gradient_relative"])," "))
                @test row["wall_slip_m_s"]==0
                @test max(row["work_relative"],row["force_relative"])<1e-8
                @test row["relative_residual"]<=1e-10
            end
            @test levels[3]["gradient_relative"]<levels[2]["gradient_relative"]<levels[1]["gradient_relative"]
            push!(err,abs(levels[3]["flow_m3_s"]/flux-1))
            if n==64 || !curve
                @test last(err)<.006
                @test abs(levels[3]["centroid_m_s"]/center-1)<.005
            end
        end
        @test all(diff(err).<0)
        flush(stdout)
    end
    normal = runone("reference",probe)
    q = normal.final.row["flow_m3_s"]
    for (tag,unit,binary,axis,start) in (("reordered","mm",false,[2.,-1.,2.],[.02,-.03,.01]),
                ("metric","m",false,[2.,-1.,2.],[.02,-.03,.01]),
                ("rotated","m",false,[-1.,5.,4.],[-.04,.01,.02]),
                ("binary","mm",true,[3.,-2.,1.],[.01,.01,.01]))
        path = G.create(tmp,tag,"ellipse";unit,binary,axis,start,shuffle=true)
        result = runone(tag,path)
        mismatch = result.final.row["flow_m3_s"]/q-1
        println("transform ",tag," dQ/Q ",mismatch," dL ",result.g.L-.16)
        @test norm(result.g.axis-normalize(axis))<1.e-6
        @test abs(result.g.L-.16)<1.e-7
        @test norm(result.g.origin-start)<1.e-7
        @test abs(mismatch)<(binary ? .001 : 1e-8)
    end
    d = deepcopy(ref)
    delete!(d["cad"],"inlet_point_m")
    d["cad"]["flow_direction"] = [-2.,1.,-2.]
    flipped = runone("flipped_axis",probe,d)
    @test norm(flipped.g.axis+normal.g.axis)<1e-12
    @test norm(flipped.g.origin-normal.g.origin-.16normal.g.axis)<1e-12
    println("swap axis dQ/Q ",flipped.final.row["flow_m3_s"]/q-1)
    @test abs(flipped.final.row["flow_m3_s"]/q-1)<.001
    d = deepcopy(ref)
    delete!(d["fluid"],"pressure_drop_Pa")
    d["fluid"]["flow_m3_s"] = q
    inverse = runone("given_flow",probe,d)
    @test abs(inverse.final.row["pressure_drop_Pa"]-.16)<1e-12
    d["fluid"]["flow_m3_s"] *= -1
    d["fluid"]["allow_reverse"] = true
    back = runone("back",probe,d)
    @test abs(back.final.row["pressure_drop_Pa"]+.16)<1e-12
    @test back.final.row["wall_force_N"]>0 && back.final.row["power_W"]>0
    @test maximum(abs.(back.final.u+normal.final.u))<1e-12
    corner = runone("L",joinpath(samples,"corner.toml"))
    @test isapprox(corner.g.area,80.e-6;rtol=1e-12)
    @test isapprox(corner.g.perimeter,.048;rtol=1e-12)
    @test corner.ok && !corner.final.row["has_centroid"]
    @test abs(corner.final.row["flow_m3_s"]/1e-7-1)<1e-10
    @test !corner.checks["local_certified"]
    flush(stdout)
end
function badcases()
    for (label,change) in (
        "no unit"=>d->delete!(d["cad"],"length_unit"),
        "inch"=>d->d["cad"]["length_unit"]="inch",
        "wrong scale"=>d->d["cad"]["length_unit"]="m",
        "length"=>d->d["cad"]["expected_length_m"]=.5,
        "no inlet"=>d->delete!(d["cad"],"inlet_point_m"),
        "two hints"=>d->d["cad"]["flow_direction"]=[1,0,0],
        "outside"=>d->d["cad"]["inlet_point_m"]=[.3,.4,.2],
        "no drive"=>d->delete!(d["fluid"],"pressure_drop_Pa"),
        "both"=>d->d["fluid"]["flow_m3_s"]=1e-7,
        "zero"=>d->d["fluid"]["pressure_drop_Pa"]=0,
        "negative"=>d->d["fluid"]["pressure_drop_Pa"]=-1,
        "density"=>d->d["fluid"]["density_kg_m3"]=0,
        "viscosity"=>d->d["fluid"]["viscosity_Pa_s"]=-1,
        "NaN"=>d->d["fluid"]["viscosity_Pa_s"]=NaN,
        "turbulent"=>d->d["fluid"]["pressure_drop_Pa"]=1000.,
        "movable wall"=>d->d["fluid"]["wall"]="slip",
        "mesh request"=>d->d["cells"]=10^9)
        reject(label) do
            d = deepcopy(ref)
            change(d)
            F.solve_profile3d(probe,d)
        end
    end
    for (tag,options) in (("taper",(scale=1.02,)),("twist",(twist=.09,)),("lean",(lean=.002,)),
            ("thin",(custom=[[-.02,-.0001],[.02,-.0001],[.02,.0001],[-.02,.0001]],)),
            ("bowtie",(custom=[[-.005,-.003],[.005,.003],[.005,-.003],[-.005,.003]],)))
        file = G.create(tmp,tag,"ellipse";options...)
        reject(()->F.solve_profile3d(file,TOML.parsefile(file)),tag)
    end
    for n in (129,193)
        file = G.create(tmp,"limit$n","ellipse",n)
        reject(()->F.solve_profile3d(file,TOML.parsefile(file)),"limit$n")
    end
    d = Dict("length_unit"=>"mm","flow_direction"=>[2.,-1.,2.])
    for label in ("open","flipped","manifold","inverted","disconnected","bend")
        p,t,_ = G.prism("ellipse",24)
        if label=="open"
            pop!(t)
        elseif label=="flipped"
            t[1] = reverse(t[1])
        elseif label=="manifold"
            push!(t,t[1])
        elseif label=="inverted"
            t = reverse.(t)
        elseif label=="bend"
            p[2] += [.003,.001,0.]
        else
            n = length(p)
            append!(p,[v+[.1,0.,0.] for v in p])
            append!(t,[v.+n for v in t])
        end
        file = joinpath(tmp,label*".stl")
        G.TubeExamples.write_mesh(file,p,t)
        reject(()->F.profile_geometry(file,d),label)
    end
    big = joinpath(tmp,"big.stl")
    write(big,zeros(UInt8,1048577))
    reject(()->F.profile_geometry(big,d),"size")
    tube = joinpath(pwd(),"examples","tubecad3d","demo.stl")
    reject(()->F.profile_geometry(tube,d),"wall with bore")
    d["flow_direction"] = [1.,2.,0.]
    reject(()->F.profile_geometry(joinpath(samples,"ellipse.stl"),d),"sideways")
    output = joinpath(tmp,"existing")
    mkdir(output)
    write(joinpath(output,"report.txt"),"keep")
    @test NuriIntegrated.main([joinpath(tmp,"taper.toml")];output)==1
    @test readdir(output)==["report.txt"] && read(joinpath(output,"report.txt"),String)=="keep"
    flush(stdout)
end
function pipes()
    for tag in ("pipe","annulus","reverse")
        path = joinpath(pwd(),"examples","pipe3d",tag*".toml")
        s = F.solve_duct(F.prepare_auto3d(F.load_field_case(path)))
        r = s.checks
        println("pipe3d ",tag," ",r["flow_m3_s"]," ",r["energy_imbalance_W"])
        NuriIntegrated.save_table(joinpath(records,tag*".toml"),r)
        @test r["flow_m3_s"]*r["pressure_drop_Pa"]>0
        @test abs(r["energy_imbalance_W"]/r["pressure_power_W"])<1e-8
    end
end
@testset "profile3d" begin
    @testset "수치 및 불변성" validation()
    @testset "거부" badcases()
    @testset "기존 관로" pipes()
end
