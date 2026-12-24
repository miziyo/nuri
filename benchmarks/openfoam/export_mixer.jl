# 도는 혼합기 (mixerVesselAMI2D)의 평균 속도 분포와 날개가 받는 모멘트를 CSV로 쓴다.
# 쓰임: julia benchmarks/openfoam/export_mixer.jl <작업 폴더> <분포 CSV> <시간 기록 CSV>
# 분포: 반지름 4 mm 띠마다 돌리는 방향 속도와 속력의 부피 평균 (STATISTICS_START 뒤의 시각을 모두 평균한다).
# 시간 기록: 시각마다 날개와 축이 받는 모멘트, 유체의 각운동량, 운동 에너지 (깊이 1 m, 밀도 1).
include("patch_values.jl")

const TURNING_RATE = 6.2832
const MIXER_VISCOSITY = 1e-5
const STATISTICS_START = 1.0
const BAND_WIDTH = 0.004

around(p, u) = (p[1] * u[2] - p[2] * u[1]) / hypot(p[1], p[2])

# 도는 격자는 처음 자리에서 TURNING_RATE t만큼 돈 자리에 있다. 분포와 모멘트는 두 벡터를 함께 되돌려도 같다.
function turned_back(vector, time)
    angle = -TURNING_RATE * time
    return [vector[1] * cos(angle) - vector[2] * sin(angle), vector[1] * sin(angle) + vector[2] * cos(angle), vector[3]]
end

function rotor_torque(mesh, faces, pressure, velocity, time)
    torque = 0.0
    for f in faces
        cell, size = mesh.owner[f], norm(mesh.areas[f])
        size > 0 || continue
        normal, center = mesh.areas[f] / size, mesh.centers[f]
        relative = turned_back(velocity[cell], time) - TURNING_RATE * [-center[2], center[1], 0.0]
        sliding = relative - dot(relative, normal) * normal
        force = pressure[cell] * mesh.areas[f] + MIXER_VISCOSITY * size / dot(normal, center - mesh.cells[cell]) * sliding
        torque += center[1] * force[2] - center[2] * force[1]
    end
    return torque
end

function main(case, profile_path, history_path)
    mesh = read_mesh(case)
    depth = maximum(point -> point[3], mesh.centers) - minimum(point -> point[3], mesh.centers)
    rotor = only(patch.faces for patch in read_patches(joinpath(mesh.mesh, "boundary")) if patch.name == "rotor")
    turning = [hypot(cell[1], cell[2]) < 0.06 for cell in mesh.cells]
    times = sort(filter(>(0), filter(!isnothing, tryparse.(Float64, readdir(case)))))
    bands = zeros(25, 3)
    open(history_path, "w") do io
        println(io, "time,torque,angular_momentum,kinetic_energy")
        for time in times
            folder = joinpath(case, isinteger(time) ? string(Int(time)) : string(time))
            pressure, velocity = only.(read_internal_field(joinpath(folder, "p"))), read_internal_field(joinpath(folder, "U"))
            momentum, energy = 0.0, 0.0
            for (n, center) in enumerate(mesh.cells)
                u = turning[n] ? turned_back(velocity[n], time) : velocity[n]
                radius, volume = hypot(center[1], center[2]), mesh.volumes[n] / depth
                momentum += volume * radius * around(center, u)
                energy += volume * sum(abs2, u) / 2
                if time >= STATISTICS_START
                    bands[floor(Int, radius / BAND_WIDTH) + 1, :] += volume * [1.0, around(center, u), norm(u)]
                end
            end
            @printf(io, "%.6g,%.6g,%.6g,%.6g\n", time, rotor_torque(mesh, rotor, pressure, velocity, time) / depth, momentum, energy)
        end
    end
    open(profile_path, "w") do io
        println(io, "radius,around,speed")
        for band in axes(bands, 1)
            bands[band, 1] > 0 || continue
            @printf(io, "%.4g,%.6g,%.6g\n", (band - 0.5) * BAND_WIDTH, bands[band, 2] / bands[band, 1], bands[band, 3] / bands[band, 1])
        end
    end
end

main(ARGS...)
