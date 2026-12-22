module ProfileExamples
using LinearAlgebra,TOML
include("tube_examples.jl")
function outline(kind,n)
    if kind=="rectangle"
        return [[-.006,-.004],[.006,-.004],[.006,.004],[-.006,.004]]
    elseif kind=="square"
        return [[-.005,-.005],[.005,-.005],[.005,.005],[-.005,.005]]
    elseif kind=="L"
        return [[-.006,-.006],[.006,-.006],[.006,-.002],[-.002,-.002],[-.002,.006],[-.006,.006]]
    end
    a,b = kind=="circle" ? (.005,.005) : (.006,.004)
    return [[a*cospi(2i/n),b*sinpi(2i/n)] for i in 0:n-1]
end

function prism(kind,n;start=[.02,-.03,.01],axis=[2.,-1.,2.],L=.16,scale=1.,twist=0.,lean=0.,custom=nothing)
    z = normalize(axis)
    seed = zeros(3)
    seed[argmin(abs.(z))] = 1.
    ex = normalize(cross(z,seed))
    ey = cross(z,ex)
    poly = isnothing(custom) ? outline(kind,n) : custom
    n = length(poly)
    center = kind=="L" ? [-.004,-.004] : [0.,0.]
    vertices = Vector{Float64}[]
    faces = NTuple{3,Int}[]
    for side in 0:1
        s,c = sincos(side*twist)
        for (x,y) in vcat(poly,[center])
            r = side==0 ? 1. : scale
            push!(vertices,start+side*L*z+(r*(x*c-y*s)+side*lean)*ex+r*(x*s+y*c)*ey)
        end
    end
    w = n+1
    for i in 1:n
        j = mod1(i+1,n)
        push!(faces,(w,j,i),(2w,w+i,w+j),(i,j,w+j),(i,w+j,w+i))
    end
    return vertices,faces,vertices[w]
end

function create(dir,name,kind,n=64;unit="mm",binary=false,shuffle=false,point=false,
                axis=[2.,-1.,2.],drive=.16,flow=false,kwargs...)
    path = joinpath(dir,name*".toml")
    if ispath(path)
        error("기존 예제 파일을 덮어쓸 수 없습니다")
    end
    p,t,inside = prism(kind,n;axis,kwargs...)
    file = name*".stl"
    TubeExamples.write_mesh(joinpath(dir,file),p,t;unit,binary,shuffle)
    cad = Dict{String,Any}("stl"=>file,"length_unit"=>unit)
    cad[point ? "inlet_point_m" : "flow_direction"] = point ? inside : axis
    fluid = Dict("density_kg_m3"=>1000.,"viscosity_Pa_s"=>.001,(flow ? "flow_m3_s" : "pressure_drop_Pa")=>drive)
    d = Dict("model"=>"profile_stl","units"=>"SI","cad"=>cad,"fluid"=>fluid)
    open(io->TOML.print(io,d;sorted=true),path,"w")
    return path
end
function examples(dir)
    create(dir,"ellipse","ellipse";point=true)
    create(dir,"rectangle","rectangle";unit="m",shuffle=true)
    create(dir,"circle","circle";shuffle=true)
    create(dir,"corner","L";point=true,flow=true,drive=1.e-7)
end
if abspath(PROGRAM_FILE)==@__FILE__
    dest = mktempdir(pwd();prefix="profile-inputs-",cleanup=false)
    examples(dest)
    println(dest)
end
end
