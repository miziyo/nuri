# 시험 기구 (단진자, 구면 진자, 이중 진자, 4절 링크, 슬라이더-크랭크)를 만든다.
# 같은 기구를 Simscape 비교 스크립트와 viewer 예제에서도 쓴다.

using NuriMultibody
using LinearAlgebra

"""
    point_mass(mass_kg) -> Solid

관성 모멘트가 0인 점 질량이다.
"""
function point_mass(mass_kg)
    return custom_solid(; mass_kg=mass_kg, moments_kg_m2=zeros(3))
end

"""
    simple_pendulum(; length_m=1.0, angle0_rad=1.0, gravity_m_s2=9.81) -> MultibodyModel

z축 Revolute에 매단 점 질량 1 kg 진자다. 중력은 −y 방향이고 각 0은 +x 방향 (수평)이다.
"""
function simple_pendulum(; length_m=1.0, angle0_rad=1.0, gravity_m_s2=9.81)
    mechanism = Mechanism(; gravity_m_s2=[0.0, -gravity_m_s2, 0.0])
    pin = revolute!(mechanism, world_frame(mechanism); name="pin", angle0_rad=angle0_rad)
    bob = rigid_transform!(mechanism, pin; translation_m=[length_m, 0.0, 0.0])
    add_solid!(mechanism, bob, point_mass(1.0))
    return compile_model(mechanism)
end

"""
    spherical_pendulum(; length_m=1.0, quaternion0, rate0_rad_s, gravity_m_s2=9.81) -> MultibodyModel

World 원점의 Spherical에 길이 L 막대 끝 점 질량 1 kg을 단 진자다. 막대는 F 좌표 −z 방향이다.
막대 축 둘레 회전이 질량 없는 자유도가 되지 않도록 막대 축 관성 1e-3 kg·m²를 둔다.
막대 축 각속도가 0이면 축대칭이라 0으로 남고, 점 질량 구면 진자와 같은 운동을 한다.
"""
function spherical_pendulum(; length_m=1.0, quaternion0=[1.0, 0.0, 0.0, 0.0], rate0_rad_s=zeros(3),
        gravity_m_s2=9.81)
    mechanism = Mechanism(; gravity_m_s2=[0.0, 0.0, -gravity_m_s2])
    ball = spherical!(mechanism, world_frame(mechanism); name="ball", quaternion0=quaternion0,
        rate0_rad_s=rate0_rad_s)
    bob = rigid_transform!(mechanism, ball; translation_m=[0.0, 0.0, -length_m])
    add_solid!(mechanism, bob, custom_solid(; mass_kg=1.0, moments_kg_m2=[0.0, 0.0, 1e-3]))
    return compile_model(mechanism)
end

"""
    double_pendulum_3d(; angle1_rad=0.7, angle2_rad=-0.4) -> MultibodyModel

축이 다른 두 Revolute로 만든 3D 이중 진자다. 첫 관절은 World z축 (중력 −y),
둘째 관절은 첫 막대 끝에서 x축 둘레로 60° 기운 축을 쓴다. 두 막대는 직육면체다.
"""
function double_pendulum_3d(; angle1_rad=0.7, angle2_rad=-0.4)
    mechanism = Mechanism(; gravity_m_s2=[0.0, -9.80665, 0.0])
    link_dimensions_m = [1.0, 0.1, 0.05]
    shoulder = revolute!(mechanism, world_frame(mechanism); name="shoulder", angle0_rad=angle1_rad)
    upper_center = rigid_transform!(mechanism, shoulder; translation_m=[0.5, 0.0, 0.0])
    add_solid!(mechanism, upper_center, Solid(Brick(link_dimensions_m); density_kg_m3=1000.0, name="upper"))
    upper_end = rigid_transform!(mechanism, shoulder; translation_m=[1.0, 0.0, 0.0],
        rotation=axis_angle_rotation([1.0, 0.0, 0.0], π / 3))
    elbow = revolute!(mechanism, upper_end; name="elbow", angle0_rad=angle2_rad)
    lower_center = rigid_transform!(mechanism, elbow; translation_m=[0.5, 0.0, 0.0])
    add_solid!(mechanism, lower_center, Solid(Brick(link_dimensions_m); density_kg_m3=1000.0, name="lower"))
    return compile_model(mechanism)
end

"""
    four_bar(; crank_angle_rad=π/3) -> MultibodyModel

Grashof 크랭크-로커 4절 링크다 (바닥 4 m, 크랭크 1 m, 커플러 3 m, 로커 3.5 m, 모두 xy 평면).
크랭크 각은 우선순위 높음, 커플러와 로커 각은 낮음 (조립이 바꾼다). 고리는 C 핀에서 자른다.
중력은 −y, 막대는 직육면체 (단면 0.1 × 0.05 m, 밀도 1000 kg/m³)다.
"""
function four_bar(; crank_angle_rad=π / 3, crank_rate_rad_s=2.0)
    ground_m = 4.0
    crank_m = 1.0
    coupler_m = 3.0
    rocker_m = 3.5
    section_m = [0.1, 0.05]
    mechanism = Mechanism(; gravity_m_s2=[0.0, -9.80665, 0.0])
    world = world_frame(mechanism)

    crank = revolute!(mechanism, world; name="A", angle0_rad=crank_angle_rad, rate0_rad_s=crank_rate_rad_s)
    add_link!(mechanism, crank, crank_m, section_m, "crank")
    crank_end = rigid_transform!(mechanism, crank; translation_m=[crank_m, 0.0, 0.0])

    coupler = revolute!(mechanism, crank_end; name="B", angle0_rad=-0.9, priority=:low)
    add_link!(mechanism, coupler, coupler_m, section_m, "coupler")
    coupler_end = rigid_transform!(mechanism, coupler; translation_m=[coupler_m, 0.0, 0.0])

    rocker_pivot = rigid_transform!(mechanism, world; translation_m=[ground_m, 0.0, 0.0])
    rocker = revolute!(mechanism, rocker_pivot; name="D", angle0_rad=1.8, priority=:low)
    add_link!(mechanism, rocker, rocker_m, section_m, "rocker")
    rocker_end = rigid_transform!(mechanism, rocker; translation_m=[rocker_m, 0.0, 0.0])

    revolute!(mechanism, coupler_end; follower=rocker_end, name="C")
    return compile_model(mechanism)
end

"""
    add_link!(mechanism, frame, length_m, section_m, name)

프레임의 +x 방향으로 뻗은 직육면체 막대 (길이 L, 단면 section_m)를 붙인다.
"""
function add_link!(mechanism, frame, length_m, section_m, name)
    center = rigid_transform!(mechanism, frame; translation_m=[length_m / 2, 0.0, 0.0])
    add_solid!(mechanism, center, Solid(Brick([length_m, section_m[1], section_m[2]]); name=name))
    return center
end

"""
    slider_crank_3d(; crank_m=0.1, rod_m=0.2, crank_angle_rad=π/2, crank_rate_rad_s=10.0) -> MultibodyModel

3D 슬라이더-크랭크다. 크랭크는 World z축 Revolute, 막대는 크랭크 핀의 Spherical,
슬라이더는 World x축을 따라 움직이는 Prismatic이다. 고리는 막대 끝과 슬라이더 사이 z축 Revolute로 닫는다.
중력은 0이다. 크랭크 끝에 원판 관성 0.01 kg·m²를 두어 1D Slider-Crank (029)와 같은 크랭크 관성을 쓴다.
"""
function slider_crank_3d(; crank_m=0.1, rod_m=0.2, crank_angle_rad=π / 2, crank_rate_rad_s=10.0,
        crank_torque_input=false)
    mechanism = Mechanism(; gravity_m_s2=zeros(3))
    world = world_frame(mechanism)

    crank = revolute!(mechanism, world; name="crank", angle0_rad=crank_angle_rad, rate0_rad_s=crank_rate_rad_s,
        torque_input=crank_torque_input)
    add_solid!(mechanism, crank, custom_solid(; mass_kg=1.0, moments_kg_m2=[0.005, 0.005, 0.01], name="flywheel"))
    crank_pin = rigid_transform!(mechanism, crank; translation_m=[crank_m, 0.0, 0.0])

    # 처음 추정: 막대가 크랭크 좌표에서 z축 둘레 −120° (슬라이더가 +x 쪽인 가지)를 향한다.
    rod = spherical!(mechanism, crank_pin; name="rod", priority=:low,
        quaternion0=quaternion_from_axis_angle([0.0, 0.0, 1.0], -2π / 3))
    add_link!(mechanism, rod, rod_m, [0.02, 0.02], "rod")
    rod_end = rigid_transform!(mechanism, rod; translation_m=[rod_m, 0.0, 0.0])

    # Prismatic은 B의 z축을 따른다. World x축을 따르도록 y축 둘레로 90° 돌린다.
    slide_base = rigid_transform!(mechanism, world; rotation=axis_angle_rotation([0.0, 1.0, 0.0], π / 2))
    slider = prismatic!(mechanism, slide_base; name="slider", position0_m=crank_m + rod_m, priority=:low)
    add_solid!(mechanism, slider, Solid(Brick([0.04, 0.04, 0.04]); mass_kg=0.5, name="slider"))
    # 슬라이더 프레임의 z는 World x다. 핀 축을 World z로 맞추려고 y축 둘레로 −90° 돌린다.
    slider_pin = rigid_transform!(mechanism, slider; rotation=axis_angle_rotation([0.0, 1.0, 0.0], -π / 2))

    revolute!(mechanism, rod_end; follower=slider_pin, name="wrist")
    return compile_model(mechanism)
end
