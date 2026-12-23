# 면 위에 그릴 때의 가로와 세로. 형상 엔진 (worker의 Frame)과 화면 (web/face_frame.js)이 같은 약속을 쓴다.

const AXIS_ALIGNED = 1 - 1e-9

"""
    face_axes(normal) -> (across, up)

바깥 법선이 `normal`인 평평한 면에서 스케치의 가로와 세로 방향. 점 P의 좌표는 (P · across, P · up)이다.

- 법선이 축에 나란하면 나머지 두 축이다: z면 (x, y), y면 (x, z), x면 (y, z).
- 비스듬하면 가로는 수평이고, 세로는 비탈을 올라간다: across = z × normal / |z × normal|, up = normal × across.
"""
function face_axes(normal)
    sizes = abs.(collect(normal))
    axis = argmax(sizes)
    if sizes[axis] >= AXIS_ALIGNED
        first_axis, second_axis = filter(!=(axis), 1:3)
        return ntuple(index -> Float64(index == first_axis), 3), ntuple(index -> Float64(index == second_axis), 3)
    end
    level = hypot(normal[1], normal[2])
    across = (-normal[2] / level, normal[1] / level, 0.0)
    up = (-normal[3] * across[2], normal[3] * across[1], level)
    return across, up
end
