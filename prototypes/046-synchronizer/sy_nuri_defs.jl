# sy_nuri.jl과 ds_nuri.jl이 함께 쓰는 도우미: 중심 매듭 없는 detent와 CSV 읽기.

# 중심 매듭 (0)을 뺀 12점 표. `:force` 13점 (peak 500 N, 폭 3 mm)과 같은 곡선이다 (중심 양쪽 기울기가 같다).
function sy_detent(initial_position_m=0.0)
    ratios = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
    values = [0, -0.25, -0.75, -1, -0.75, -0.25, 0.25, 0.75, 1, 0.75, 0.25, 0]
    return TranslationalDetent(; parameterization=:tlu, relative_positions_m=ratios .* 0.0015,
        forces_N=values .* 500.0, interpolation=:linear, initial_position_m)
end

function sy_read_csv(path)
    # 머리글 줄 (글자로 시작)과 빈 줄은 건너뛴다.
    rows = [parse.(Float64, split(line, ',')) for line in eachline(path) if !isempty(strip(line)) && !isletter(first(strip(line)))]
    return reduce(vcat, permutedims.(rows))
end
