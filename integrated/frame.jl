function local_input(config,temp)
    if isnothing(config.frame)
        f = (;R=Matrix{Float64}(I,3,3),origin=zeros(3),scale=config.g["scale"],mode="legacy")
        return merge(config,(;pose=f,metadata=F.frame_info(f)))
    end
    g = deepcopy(config.g)
    scale = F.frame_scale(config.frame)
    haskey(g,"scale") && F.positive(g,"scale")!=scale && F.invalid("scale과 stl_unit이 일치하지 않습니다")
    fluid = F.frame_read(g["fluid"],scale)
    wall = F.frame_read(g["wall"],scale)
    pose = F.frame_fit(fluid,config.frame,g["inlet"],g["contact"])
    metadata = F.frame_info(pose)
    for (name,raw,roles) in (("fluid",fluid,("inlet","outlet","contact")),("wall",wall,("fixed",)))
        part = F.local_shell(raw,pose)
        metadata[name*"_projection_m"] = part.residual
        metadata[name*"_precision_m"] = raw.tol
        for key in roles
            g[key],metadata[key] = F.frame_select(raw,part,pose,g[key],key)
        end
        probe = name*"_probe_m"
        g[probe] = F.frame_local(pose,F.vector3(g[probe],probe))
        g[name] = joinpath(temp,name*".stl")
        F.Geo.write_stl(g[name],part.shell.mesh)
    end
    g["scale"] = 1.0
    return merge(config,(;g,pose,metadata))
end

# 입력 배열 순서는 xx, yy, zz, xy, yz, zx. 변형률 전단은 공학 전단이다.
function world_six(R,v,shear)
    xx,yy,zz,xy,yz,zx = v
    T = [xx xy/shear zx/shear; xy/shear yy yz/shear; zx/shear yz/shear zz]
    return F.wall_vector(R*T*R',shear)
end

function world_results(pose,results)
    R = pose.R
    out = Dict{String,Any}("flow"=>F.world_flow(pose,results["flow"].checks))
    haskey(results,"load") || return out
    load = results["load"].checks
    origin = F.frame_world(pose,load["moment_origin_m"])
    out["moment_origin_m"] = zeros(3)
    out["local_moment_reference_world_m"] = origin
    out["stress_center_m"] = F.frame_world(pose,load["stress_center_m"])
    out["tensor_components"] = "xx yy zz xy yz zx | strain engineering shear"
    function transform!(dest,source,force,moment)
        dest[force] = R*source[force]
        dest[moment] = R*source[moment]+cross(origin,dest[force])
    end
    transform!(out,load,"source_force_N","source_moment_Nm")
    for name in ("pressure","thermal","combined")
        row = load[name]
        w = Dict{String,Any}("interior_displacement_m"=>R*row["interior_displacement_m"],
            "interior_stress_Pa"=>world_six(R,row["interior_stress_Pa"],1.),
            "interior_strain"=>world_six(R,row["interior_strain"],2.))
        transform!(w,row,"mechanical_N","mechanical_moment_Nm")
        transform!(w,row,"reaction_N","reaction_moment_Nm")
        w["net_force_N"] = w["mechanical_N"]+w["reaction_N"]
        w["net_moment_Nm"] = w["mechanical_moment_Nm"]+w["reaction_moment_Nm"]
        out[name] = w
    end
    return out
end

function world_report(world,meta)
    io = IOBuffer()
    fmt(x) = "["*join((@sprintf("%.8g",q) for q in x),", ")*"]"
    println(io,"\n전역 좌표계 · 위의 벡터와 단면 그림은 지역 좌표계 기준입니다.")
    println(io,"  지역 원점 [m] ",fmt(meta["origin_m"]),"   지역 x, y, z축 ",join(fmt.(meta["axes_columns"])," "))
    println(io,"  유체 관측점 [m] ",fmt(world["flow"]["probe_m"]),"   속도 [m/s] ",fmt(world["flow"]["probe_velocity_m_s"]))
    if haskey(world,"combined")
        a = world["combined"]
        println(io,"  고체 관측점 [m] ",fmt(world["stress_center_m"]),"   동시 변위 [m] ",fmt(a["interior_displacement_m"]))
        println(io,"  응력 xx yy zz xy yz zx [Pa] ",fmt(a["interior_stress_Pa"]))
        println(io,"  지지 반력 [N] ",fmt(a["reaction_N"]),"   전역 원점 기준 반력 모멘트 [N·m] ",fmt(a["reaction_moment_Nm"]))
        println(io,"  순힘 [N] ",fmt(a["net_force_N"]),"   전역 원점 기준 순모멘트 [N·m] ",fmt(a["net_moment_Nm"]))
    end
    return String(take!(io))
end
