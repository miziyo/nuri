# viewer가 읽는 물체 자세 CSV와 형상 JSON을 쓴다.
# CSV 한 줄은 시각 하나, 물체 하나의 World 좌표 자세다.

"""
    rotation_quaternion(rotation) -> Vector{Float64}

회전 행렬 R을 사원수 [w, x, y, z] (w ≥ 0)로 바꾼다 (Shepperd 방법: 가장 큰 성분부터 구한다).

    w = ½ √(1 + tr R),  x = (R₃₂ − R₂₃)/(4w), …
"""
function rotation_quaternion(rotation::AbstractMatrix)
    trace = rotation[1, 1] + rotation[2, 2] + rotation[3, 3]
    candidates = [trace, rotation[1, 1], rotation[2, 2], rotation[3, 3]]
    largest = argmax(candidates)
    if largest == 1
        scalar = 0.5 * sqrt(1 + trace)
        quaternion = [scalar,
                      (rotation[3, 2] - rotation[2, 3]) / (4 * scalar),
                      (rotation[1, 3] - rotation[3, 1]) / (4 * scalar),
                      (rotation[2, 1] - rotation[1, 2]) / (4 * scalar)]
    elseif largest == 2
        x = 0.5 * sqrt(1 + rotation[1, 1] - rotation[2, 2] - rotation[3, 3])
        quaternion = [(rotation[3, 2] - rotation[2, 3]) / (4 * x),
                      x,
                      (rotation[1, 2] + rotation[2, 1]) / (4 * x),
                      (rotation[1, 3] + rotation[3, 1]) / (4 * x)]
    elseif largest == 3
        y = 0.5 * sqrt(1 - rotation[1, 1] + rotation[2, 2] - rotation[3, 3])
        quaternion = [(rotation[1, 3] - rotation[3, 1]) / (4 * y),
                      (rotation[1, 2] + rotation[2, 1]) / (4 * y),
                      y,
                      (rotation[2, 3] + rotation[3, 2]) / (4 * y)]
    else
        z = 0.5 * sqrt(1 - rotation[1, 1] - rotation[2, 2] + rotation[3, 3])
        quaternion = [(rotation[2, 1] - rotation[1, 2]) / (4 * z),
                      (rotation[1, 3] + rotation[3, 1]) / (4 * z),
                      (rotation[2, 3] + rotation[3, 2]) / (4 * z),
                      z]
    end
    if quaternion[1] < 0
        quaternion = -quaternion
    end
    return quaternion
end

"""
    write_motion_csv(path, model, times_s, states) -> path

물체 자세를 CSV로 쓴다. 열: `t,body,x,y,z,qw,qx,qy,qz`.
`body`는 물체를 만든 관절 이름, (x, y, z) [m]는 물체 프레임 원점의 World 좌표,
q는 물체 축을 World 좌표로 돌리는 사원수다. `states`의 열 하나가 시각 하나의 상태 x다.
"""
function write_motion_csv(path::AbstractString, model::MultibodyModel, times_s::AbstractVector,
        states::AbstractMatrix)
    if length(times_s) != size(states, 2)
        throw(ArgumentError("times and state columns must have the same length"))
    end
    open(path, "w") do io
        println(io, "t,body,x,y,z,qw,qx,qy,qz")
        for column in eachindex(times_s)
            poses = body_world_poses(model, states[:, column])
            for body in eachindex(poses)
                pose = poses[body]
                quaternion = rotation_quaternion(pose.rotation)
                values = vcat(pose.translation_m, quaternion)
                println(io, times_s[column], ",", model.joints[body].name, ",", join(values, ","))
            end
        end
    end
    return path
end

function json_number_list(values)
    return "[" * join(values, ", ") * "]"
end

function json_shape(solid::Solid)
    geometry = solid.geometry
    if geometry isa Brick
        return "\"shape\": \"brick\", \"dimensions\": $(json_number_list(geometry.dimensions_m))"
    end
    if geometry isa Cylinder
        return "\"shape\": \"cylinder\", \"radius\": $(geometry.radius_m), \"length\": $(geometry.length_m)"
    end
    if geometry isa Sphere
        return "\"shape\": \"sphere\", \"radius\": $(geometry.radius_m)"
    end
    # 직접 관성 Solid는 질량 중심의 작은 구로 그린다.
    return "\"shape\": \"point\", \"center_of_mass\": $(json_number_list(solid.center_of_mass_m))"
end

"""
    write_shapes_json(path, model) -> path

viewer가 물체에 붙일 형상을 JSON으로 쓴다. 항목마다 물체 이름 (`body`), 물체 프레임 안의 자세
(`translation` [m], `quaternion` [w, x, y, z]), 모양과 크기 [m], 색 (RGB 0~1)을 담는다.
"""
function write_shapes_json(path::AbstractString, model::MultibodyModel)
    entries = String[]
    for index in eachindex(model.solids)
        solid = model.solids[index]
        pose = model.solid_poses[index]
        body_name = model.joints[model.solid_bodies[index]].name
        push!(entries, "  {\"name\": \"$(solid.name)\", \"body\": \"$(body_name)\", " *
            "\"translation\": $(json_number_list(pose.translation_m)), " *
            "\"quaternion\": $(json_number_list(rotation_quaternion(pose.rotation))), " *
            "$(json_shape(solid)), \"color\": $(json_number_list(solid.color))}")
    end
    open(path, "w") do io
        println(io, "[")
        println(io, join(entries, ",\n"))
        println(io, "]")
    end
    return path
end
