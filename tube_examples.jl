# 원통 입력 생성 전용. 기존 파일은 덮어쓰지 않는다.
module TubeExamples
using LinearAlgebra, TOML

function tube(n; a=.005,b=.009,L=.16,start=[.025,-.04,.01],dir=[2.,-1.,2.],levels=[0.,1.],
              shift=0.,oval=1.,taper=0.,bend=0.,step=0.,phase=.17)
    z=normalize(dir)
    seed=zeros(3); seed[argmin(abs.(z))]=1
    u=normalize(cross(z,seed)); v=cross(z,u)
    points=Vector{Float64}[]
    for t in levels, rad in (a,b), k in 0:n-1
        θ=2π*k/n+phase
        r=rad+t*taper+(t>=.5 ? step : 0.)
        p=start+t*L*z+(r*oval*cos(θ)+(rad==a ? shift : 0.)+bend*4t*(1-t))*u+r*sin(θ)*v
        push!(points,p)
    end
    f=NTuple{3,Int}[]
    function quad(i,j,k,l)
        if iseven(i)
            push!(f,(i,j,k),(i,k,l))
        else
            push!(f,(i,j,l),(j,k,l))
        end
    end
    width=2n
    last=width*(length(levels)-1)
    for i in 1:n
        j=mod1(i+1,n)
        quad(i,j,j+n,i+n)
        quad(last+i,last+i+n,last+j+n,last+j)
        for offset in 0:width:last-1
            l=offset+i; m=offset+j
            quad(l,l+width,m+width,m)
            quad(l+n,m+n,m+n+width,l+n+width)
        end
    end
    return points,f
end

function write_mesh(path,points,faces;unit="mm",binary=false,shuffle=false)
    ispath(path) && error("출력 경로가 이미 있습니다")
    order=collect(eachindex(faces))
    if shuffle
        # 난수 생성기에 의존하지 않는 순열
        sort!(order;by=i->mod(7919i,104729))
    end
    factor=unit=="mm" ? 1000. : 1.
    open(path,"w") do io
        if binary
            write(io,zeros(UInt8,80),htol(UInt32(length(faces))))
        else
            println(io,"solid nuri")
        end
        for id in order
            tri=faces[id]
            a,b,c=map(i->points[i]*factor,tri)
            N=cross(b-a,c-a)
            normal=iszero(norm(N)) ? zeros(3) : normalize(N)
            if binary
                for p in (normal,a,b,c), t in p
                    write(io,htol(reinterpret(UInt32,Float32(t))))
                end
                write(io,UInt16(0))
            else
                println(io,"facet normal ",join(normal," "),"\nouter loop")
                for p in (a,b,c)
                    println(io,"vertex ",join(p," "))
                end
                println(io,"endloop\nendfacet")
            end
        end
        binary || println(io,"endsolid nuri")
    end
end

function create(dir,name,n;unit="mm",binary=false,shuffle=false,point=false,
                start=[.025,-.04,.01],axis=[2.,-1.,2.],a=.005,b=.009,L=.16)
    path=joinpath(dir,name*".toml")
    ispath(path) && error("설정 파일이 이미 있습니다")
    template=TOML.parsefile(joinpath(@__DIR__,"examples","cylinder3d","fixed.toml"))
    delete!(template,"pipe")
    template["model"]="tube_stl"
    template["name"]="중공 원관 · "*name
    cad=Dict{String,Any}("stl"=>name*".stl","length_unit"=>unit)
    cad[point ? "inlet_point_m" : "flow_direction"]=point ? start : axis
    template["cad"]=cad
    mesh=tube(n;a,b,L,start,dir=axis)
    write_mesh(joinpath(dir,cad["stl"]),mesh...;unit,binary,shuffle)
    open(io->TOML.print(io,template;sorted=true),path,"w")
    return path
end

function examples(dir)
    create(dir,"demo",48;point=true)
    create(dir,"binary",96;binary=true,unit="m",shuffle=true)
    create(dir,"oriented",24;unit="m",shuffle=true,start=[-.07,.03,.09],axis=[-3.,4.,5.])
end
if abspath(PROGRAM_FILE)==@__FILE__
    dir=mktempdir(pwd();prefix="tube-inputs-",cleanup=false)
    examples(dir)
    println("생성 경로 ",dir)
end
end
