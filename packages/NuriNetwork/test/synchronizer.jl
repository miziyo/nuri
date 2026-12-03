# 합성 부품과 Synchronizer, Double-Sided Synchronizer의 펼침, 원자성, 하위 부품 매개변수, 검사 오류,
# 손 조립과의 일치, 시험 모델 SY1~SY6과 DS1~DS3의 기준해 정확도와 사건 수, 희소·조밀 일치, CLI를 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures

# 회로망의 상태 (부품 수, 마디, 마디 분야, 이름, 연결)를 복사한다. 오류가 난 뒤에 같은지 비교한다.
function sync_test_snapshot(network)
    return (components=length(network.components), nodes=copy(network.nodes),
        node_domains=copy(network.node_domains), names=copy(network.names), name_set=copy(network.name_set),
        connections=deepcopy(network.connections))
end

# action이 ArgumentError를 던지고 회로망이 그대로인지 확인한다.
function sync_test_assert_atomic(action, network)
    before = sync_test_snapshot(network)
    @test_throws ArgumentError action()
    @test sync_test_snapshot(network) == before
    return nothing
end

# 예외가 ArgumentError이면 그 문장을 반환한다. 오류가 나지 않으면 빈 문자열이다.
function sync_test_error_message(action)
    try
        action()
    catch error
        if error isa ArgumentError
            return error.msg
        end
        rethrow()
    end
    return ""
end

# 마디 h (회전), r (회전), s (직선), w (회전)를 가진 회로망이다.
function sync_test_base_network()
    network = PhysicalNetwork()
    add_component!(network, "jh", Inertia(; inertia_kg_m2=0.05), "h")
    add_component!(network, "jr", Inertia(; inertia_kg_m2=0.1), "r")
    add_component!(network, "m", Mass(; mass_kg=1.0), "s")
    add_component!(network, "jw", Inertia(; inertia_kg_m2=0.2), "w")
    return network
end

# 표 구간 번호를 찾아 Translational Detent의 노치 곡선 힘 F_d(x) [N]을 계산한다 (구간 0과 매듭 수는 끝 값).
function sync_test_notch_force(detent, position_m)
    table = detent.table
    interval = clamp(searchsortedlast(table.positions, position_m), 0, length(table.positions))
    return NuriNetwork.detent_interval_value(table, position_m, interval)
end

# 두 Translational Detent의 표와 계수가 모두 같은지 확인한다.
function sync_test_same_detent(left, right)
    for field in fieldnames(NuriNetwork.DetentTable)
        if getfield(left.table, field) != getfield(right.table, field)
            return false
        end
    end
    if left.viscous != right.viscous
        return false
    end
    if left.kinetic != right.kinetic
        return false
    end
    if left.threshold_velocity != right.threshold_velocity
        return false
    end
    return left.initial_position == right.initial_position
end

# 두 합성 부품의 하위 부품이 모두 같은지 확인한다 (같은 타입이고 필드마다 같다).
function sync_test_same_composite(left, right)
    if typeof(left) != typeof(right)
        return false
    end
    for field in fieldnames(typeof(left))
        left_part = getfield(left, field)
        right_part = getfield(right, field)
        if left_part isa TranslationalDetent
            if !sync_test_same_detent(left_part, right_part)
                return false
            end
        elseif left_part != right_part
            return false
        end
    end
    return true
end

# 임시 파일에 케이스 TOML을 써서 읽는다.
function sync_test_case_from_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "case.toml")
        write(path, text)
        return load_case(path)
    end
end

# 블록 `net`의 부품 하나를 TOML 글로 쓴다. fields는 "키 = 값" 줄의 목록이다.
function sync_test_toml_component(name, type, nodes, fields)
    node_text = join(("\"$node\"" for node in nodes), ", ")
    lines = ["[[block.component]]", "name = \"$name\"", "type = \"$type\"", "nodes = [$node_text]"]
    append!(lines, fields)
    return join(lines, "\n") * "\n\n"
end

# 힘 합 블록 f, 항 블록 f_k, 연결을 TOML 글로 쓴다. load는 (:ramp, 시작 시각, 기울기) 또는 (:step, 시각, 크기)의 목록이다.
function sync_test_toml_load(load)
    sign_text = join(fill(1, length(load)), ", ")
    text = "[[block]]\nname = \"f\"\ntype = \"sum\"\nsigns = [$sign_text]\n\n"
    for (index, (kind, time_s, value)) in enumerate(load)
        text *= "[[block]]\nname = \"f_$index\"\n"
        if kind == :ramp
            text *= "type = \"ramp\"\nslope = $value\nstart_time = $time_s\n\n"
        else
            text *= "type = \"step\"\nt_step = $time_s\nbefore = 0.0\nafter = $value\nzero_crossing = true\n\n"
        end
    end
    for index in eachindex(load)
        text *= "[[connection]]\nfrom = \"f_$index:1\"\nto = \"f:$index\"\n\n"
    end
    text *= "[[connection]]\nfrom = \"f:1\"\nto = \"net:1\"\n"
    return text
end

function sync_test_case_header()
    return "[case]\nname = \"sync_test\"\nsolver = \"system\"\n\n[simulation]\nt_end = 3.0\nn_steps = 100\n" *
        "method = \"dopri5\"\nrelative_tolerance = 1e-8\nabsolute_tolerance = 1e-11\n\n" *
        "[[block]]\nname = \"net\"\ntype = \"physical_network\"\n\n"
end

# Synchronizer 시험 모델 (sh, sr, jh, jr, dh, dr, sync, m, fs)의 케이스 글이다. sync_fields는 sync 부품의 키 목록이다.
function sync_test_single_case_text(sync_fields, speeds, load)
    text = sync_test_case_header()
    text *= sync_test_toml_component("sh", "rotational_motion_sensor", ("h", "ground"), String[])
    text *= sync_test_toml_component("sr", "rotational_motion_sensor", ("r", "ground"), String[])
    text *= sync_test_toml_component("jh", "inertia", ("h",), ["inertia = 0.05", "w = $(speeds[1])"])
    text *= sync_test_toml_component("jr", "inertia", ("r",), ["inertia = 0.1", "w = $(speeds[2])"])
    text *= sync_test_toml_component("dh", "rotational_damper", ("h", "ground"), ["D = 0.05"])
    text *= sync_test_toml_component("dr", "rotational_damper", ("r", "ground"), ["D = 0.3"])
    text *= sync_test_toml_component("sync", "synchronizer", ("h", "r", "s"), sync_fields)
    text *= sync_test_toml_component("m", "mass", ("s",), ["mass = 1.0"])
    text *= sync_test_toml_component("fs", "controlled_force_source", ("s", "ground"), String[])
    return text * sync_test_toml_load(load)
end

# Double-Sided 시험 모델 (sa, sr, sb, ja, jb, jr, da, db, dr, sync, m, fs, ms)의 케이스 글이다.
function sync_test_double_case_text(sync_fields, speeds, load)
    text = sync_test_case_header()
    text *= sync_test_toml_component("sa", "rotational_motion_sensor", ("ha", "ground"), String[])
    text *= sync_test_toml_component("sr", "rotational_motion_sensor", ("r", "ground"), String[])
    text *= sync_test_toml_component("sb", "rotational_motion_sensor", ("hb", "ground"), String[])
    text *= sync_test_toml_component("ja", "inertia", ("ha",), ["inertia = 0.05", "w = $(speeds[1])"])
    text *= sync_test_toml_component("jb", "inertia", ("hb",), ["inertia = 0.05", "w = $(speeds[3])"])
    text *= sync_test_toml_component("jr", "inertia", ("r",), ["inertia = 0.1", "w = $(speeds[2])"])
    text *= sync_test_toml_component("da", "rotational_damper", ("ha", "ground"), ["D = 0.05"])
    text *= sync_test_toml_component("db", "rotational_damper", ("hb", "ground"), ["D = 0.05"])
    text *= sync_test_toml_component("dr", "rotational_damper", ("r", "ground"), ["D = 0.3"])
    text *= sync_test_toml_component("sync", "double_sided_synchronizer", ("ha", "r", "hb", "s"), sync_fields)
    text *= sync_test_toml_component("m", "mass", ("s",), ["mass = 1.0"])
    text *= sync_test_toml_component("fs", "controlled_force_source", ("s", "ground"), String[])
    text *= sync_test_toml_component("ms", "translational_motion_sensor", ("s", "ground"), String[])
    return text * sync_test_toml_load(load)
end

@testset "046. Synchronizer와 Double-Sided Synchronizer" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    example_path = joinpath(REPO, "examples", "system", "synchronizer.toml")

    @testset "1. 합성 부품 펼침" begin
        @test Synchronizer() isa CompositeComponent
        @test DoubleSidedSynchronizer() isa CompositeComponent
        @test !isa(Synchronizer(), Component)
        @test composite_port_domains(Synchronizer()) ==
            (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
        @test composite_port_domains(DoubleSidedSynchronizer()) ==
            (MechanicalRotational, MechanicalRotational, MechanicalRotational, MechanicalTranslational)

        # 하위 부품 목록: (이름 끝, 부품, 포트). 정수는 바깥 포트 번호, 문자열은 안쪽 마디다.
        synchronizer = Synchronizer()
        parts = composite_parts(synchronizer)
        @test [part[1] for part in parts] == ["dog", "cone", "detent"]
        @test [part[3] for part in parts] == [(1, 2, 3), (2, 1, "sc"), (3, "sc")]
        @test parts[1][2] === synchronizer.dog
        @test parts[2][2] === synchronizer.cone
        @test parts[3][2] === synchronizer.detent
        double = DoubleSidedSynchronizer()
        double_parts = composite_parts(double)
        @test [part[1] for part in double_parts] == ["dog_a", "cone_a", "dog_b", "cone_b", "detent"]
        @test [part[3] for part in double_parts] ==
            [(1, 2, 4), (2, 1, "sc"), (3, 2, 4), (2, 3, "sc"), (4, "sc")]

        # Synchronizer: 하위 부품 셋과 안쪽 마디 sync/sc가 생기고 돌려준 번호가 그 부품이다.
        network = PhysicalNetwork()
        indices = add_component!(network, "sync", Synchronizer(), "h", "r", "s")
        @test indices == [1, 2, 3]
        @test network.names == ["sync/dog", "sync/cone", "sync/detent"]
        @test length(network.node_domains) == 4
        @test sort(collect(keys(network.nodes))) == ["h", "r", "s", "sync/sc"]
        @test network.node_domains[network.nodes["sync/sc"]] == MechanicalTranslational
        @test network.connections[1] == [network.nodes["h"], network.nodes["r"], network.nodes["s"]]
        @test network.connections[2] == [network.nodes["r"], network.nodes["h"], network.nodes["sync/sc"]]
        @test network.connections[3] == [network.nodes["s"], network.nodes["sync/sc"]]

        # 앞에 부품이 있으면 번호가 이어진다.
        network = sync_test_base_network()
        indices = add_component!(network, "sync", Synchronizer(), "h", "r", "s")
        @test indices == [5, 6, 7]
        @test network.names[indices] == ["sync/dog", "sync/cone", "sync/detent"]
        @test network.components[indices[1]] isa FrictionDogClutch{:conserving}
        @test network.components[indices[2]] isa ConeClutch{:conserving}
        @test network.components[indices[3]] isa TranslationalDetent

        # dog_model마다 하위 부품 타입이 다르다.
        dog_types = ((:clutch, FrictionDogClutch{:conserving}), (:backlash, BacklashDogClutch{:conserving}),
            (:dynamicmodal, ModalDogClutch))
        for (dog_model, dog_type) in dog_types
            network = PhysicalNetwork()
            indices = add_component!(network, "sync", Synchronizer(; dog_model), "h", "r", "s")
            @test network.components[indices[1]] isa dog_type
            @test network.components[indices[2]] isa ConeClutch{:conserving}
            @test network.components[indices[3]] isa TranslationalDetent
        end

        # "ground"는 바깥 마디로 쓸 수 있다 (연결 번호 0).
        network = PhysicalNetwork()
        add_component!(network, "sync", Synchronizer(), "h", "ground", "s")
        @test network.connections[1] == [network.nodes["h"], 0, network.nodes["s"]]
        @test network.connections[2] == [0, network.nodes["h"], network.nodes["sync/sc"]]

        # Double-Sided: 하위 부품 다섯과 안쪽 마디 하나다.
        network = PhysicalNetwork()
        indices = add_component!(network, "sync", DoubleSidedSynchronizer(), "ha", "r", "hb", "s")
        @test indices == [1, 2, 3, 4, 5]
        @test network.names == ["sync/dog_a", "sync/cone_a", "sync/dog_b", "sync/cone_b", "sync/detent"]
        @test sort(collect(keys(network.nodes))) == ["ha", "hb", "r", "s", "sync/sc"]
        @test network.connections[1] == [network.nodes["ha"], network.nodes["r"], network.nodes["s"]]
        @test network.connections[2] == [network.nodes["r"], network.nodes["ha"], network.nodes["sync/sc"]]
        @test network.connections[3] == [network.nodes["hb"], network.nodes["r"], network.nodes["s"]]
        @test network.connections[4] == [network.nodes["r"], network.nodes["hb"], network.nodes["sync/sc"]]
        @test network.connections[5] == [network.nodes["s"], network.nodes["sync/sc"]]
        for (dog_model, dog_type) in dog_types
            network = PhysicalNetwork()
            indices = add_component!(network, "sync", DoubleSidedSynchronizer(; dog_model), "ha", "r", "hb", "s")
            @test network.components[indices[1]] isa dog_type
            @test network.components[indices[2]] isa ConeClutch{:conserving}
            @test network.components[indices[3]] isa dog_type
            @test network.components[indices[4]] isa ConeClutch{:conserving}
            @test network.components[indices[5]] isa TranslationalDetent
        end

        # 두 합성 부품을 같은 회로망에 더하면 안쪽 마디가 이름으로 나뉜다.
        network = PhysicalNetwork()
        add_component!(network, "first", Synchronizer(), "h", "r", "s")
        add_component!(network, "second", Synchronizer(), "h", "r", "s")
        @test haskey(network.nodes, "first/sc")
        @test haskey(network.nodes, "second/sc")
        @test length(network.names) == 6
    end

    @testset "2. 원자성" begin
        # 마디 수가 맞지 않는다.
        network = sync_test_base_network()
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "h", "r")
        end
        message = sync_test_error_message(() -> add_component!(network, "sync", Synchronizer(), "h", "r"))
        @test occursin("sync (", message)
        @test occursin("needs 3 nodes, got 2", message)
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", DoubleSidedSynchronizer(), "h", "r", "s")
        end

        # 분야가 틀린 마디: S 자리에 회전 마디다.
        network = sync_test_base_network()
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "h", "r", "w")
        end
        @test sync_test_error_message(() -> add_component!(network, "sync", Synchronizer(), "h", "r", "w")) ==
            "sync port 3 is $MechanicalTranslational, node w is $MechanicalRotational"
        # 새 마디 이름 하나가 서로 다른 분야의 두 포트에 쓰인다.
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "x", "r", "x")
        end
        # 직선 마디가 H 자리에 온다.
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "s", "r", "s")
        end

        # 이미 있는 하위 이름: 다른 부품이 sync/cone이라는 이름을 쓰고 있다.
        network = sync_test_base_network()
        add_component!(network, "sync/cone", Inertia(; inertia_kg_m2=0.3), "h")
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "h", "r", "s")
        end
        @test sync_test_error_message(() -> add_component!(network, "sync", Synchronizer(), "h", "r", "s")) ==
            "duplicate component name: sync/cone"
        network = sync_test_base_network()
        add_component!(network, "sync/detent", Inertia(; inertia_kg_m2=0.3), "h")
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", DoubleSidedSynchronizer(), "h", "r", "w", "s")
        end

        # 이미 있는 안쪽 마디: 회로망에 sync/sc가 있다.
        network = sync_test_base_network()
        add_component!(network, "mc", Mass(; mass_kg=0.1), "sync/sc")
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "h", "r", "s")
        end
        @test sync_test_error_message(() -> add_component!(network, "sync", Synchronizer(), "h", "r", "s")) ==
            "internal node sync/sc already exists"
        # 바깥 마디 이름이 안쪽 마디와 같다.
        network = sync_test_base_network()
        sync_test_assert_atomic(network) do
            add_component!(network, "sync", Synchronizer(), "h", "r", "sync/sc")
        end

        # 오류가 없던 회로망에는 그대로 더해진다.
        network = sync_test_base_network()
        add_component!(network, "sync", Synchronizer(), "h", "r", "s")
        @test length(network.components) == 7
    end

    @testset "3. 하위 부품 매개변수" begin
        # detent 표는 peak 방식 13점과 같은 힘 곡선이고 가운데 점 (0, 0)이 없다.
        synchronizer = Synchronizer()
        peak_detent = TranslationalDetent(; peak_force_N=500, notch_width_m=0.003)
        @test length(synchronizer.detent.table.positions) == 12
        @test length(peak_detent.table.positions) == 13
        worst_difference_N = 0.0
        for position_m in range(-0.002, 0.002; length=41)
            difference_N = abs(sync_test_notch_force(synchronizer.detent, position_m) -
                sync_test_notch_force(peak_detent, position_m))
            worst_difference_N = max(worst_difference_N, difference_N)
        end
        @test worst_difference_N <= 1e-12
        @test synchronizer.detent.kinetic == peak_detent.kinetic
        @test synchronizer.detent.viscous == peak_detent.viscous
        @test synchronizer.detent.threshold_velocity == peak_detent.threshold_velocity
        @test synchronizer.detent.initial_position == 0.0
        # 가운데 매듭 (0 m)이 없고 힘 표는 ±peak를 지난다.
        @test 0.0 ∉ synchronizer.detent.table.positions
        @test maximum(abs, synchronizer.detent.table.values) == 500.0
        # 처음 위치는 dog와 cone의 처음 위치 차이다 (풀린 cone은 처음 위치가 gap 3 mm 이하여야 한다).
        offset = Synchronizer(; dog_initial_position_m=0.012, cone_initial_position_m=0.0025)
        @test offset.detent.initial_position == 0.012 - 0.0025
        scaled = Synchronizer(; peak_force_N=300.0, notch_width_m=0.004)
        @test maximum(abs, scaled.detent.table.values) == 300.0
        @test scaled.detent.table.positions[end] == 0.002

        # 기본값: dog 간격 5 mm, cone 간격 3 mm, dog 연결 점성 100, cone 연결 점성 0, 방향과 back_stop.
        @test synchronizer.dog.ring_hub_gap_m == 0.005
        @test synchronizer.cone.ring_hub_gap_m == 0.003
        @test synchronizer.dog.linkage_viscous_N_s_m == 100.0
        @test synchronizer.cone.linkage_viscous_N_s_m == 0.0
        @test synchronizer.dog.direction_sign == 1.0
        @test synchronizer.cone.direction_sign == 1.0
        @test synchronizer.dog.back_stop
        @test synchronizer.cone.back_stop

        # 키워드는 하위 부품에 그대로 간다.
        custom = Synchronizer(; direction=:negative, back_stop=false, engagement_speed_rad_s=7.0,
            dog_ring_hub_gap_m=0.006, cone_ring_hub_gap_m=0.002, tooth_height_m=0.012,
            engagement_overlap_m=0.002, dog_stop_stiffness_N_m=2e6, cone_stop_stiffness_N_m=3e6,
            dog_stop_damping_N_s_m=2e3, cone_stop_damping_N_s_m=3e3, dog_linkage_viscous_N_s_m=80.0,
            max_torque_N_m=800.0, mean_radius_m=0.06, dog_initial_position_m=-0.004,
            cone_initial_position_m=-0.001)
        @test custom.dog.direction_sign == -1.0
        @test custom.cone.direction_sign == -1.0
        @test !custom.dog.back_stop
        @test !custom.cone.back_stop
        @test custom.dog.engagement_speed_rad_s == 7.0
        @test custom.dog.ring_hub_gap_m == 0.006
        @test custom.cone.ring_hub_gap_m == 0.002
        @test custom.dog.tooth_height_m == 0.012
        @test custom.dog.engagement_overlap_m == 0.002
        @test custom.dog.stop_stiffness_N_m == 2e6
        @test custom.cone.stop_stiffness_N_m == 3e6
        @test custom.dog.stop_damping_N_s_m == 2e3
        @test custom.cone.stop_damping_N_s_m == 3e3
        @test custom.dog.linkage_viscous_N_s_m == 80.0
        @test custom.dog.max_torque_N_m == 800.0
        @test custom.dog.mean_radius_m == 0.06
        @test custom.dog.initial_position_m == -0.004
        @test custom.cone.initial_position_m == -0.001
        @test custom.detent.initial_position == (-0.004) - (-0.001)
        @test Synchronizer(; dog_model=:backlash, initial_angle_rad=0.1).dog.initial_angle_rad == 0.1
        @test Synchronizer(; dog_model=:dynamicmodal, engaged_viscous_N_s_m=120.0).dog.engaged_viscous_N_s_m == 120.0

        # Double-Sided: A는 negative, B는 positive, back_stop 없음, 연결 점성은 반이다.
        double = DoubleSidedSynchronizer()
        @test double.dog_a.direction_sign == -1.0
        @test double.dog_b.direction_sign == 1.0
        @test double.cone_a.direction_sign == -1.0
        @test double.cone_b.direction_sign == 1.0
        @test !double.dog_a.back_stop
        @test !double.dog_b.back_stop
        @test !double.cone_a.back_stop
        @test !double.cone_b.back_stop
        @test double.dog_a.linkage_viscous_N_s_m == 50.0
        @test double.dog_b.linkage_viscous_N_s_m == 50.0
        @test double.cone_a.linkage_viscous_N_s_m == 0.0
        @test double.cone_b.linkage_viscous_N_s_m == 0.0
        @test double.detent.kinetic == peak_detent.kinetic
        backlash = DoubleSidedSynchronizer(; dog_model=:backlash, initial_angle_a_rad=0.1, initial_angle_b_rad=0.2)
        @test backlash.dog_a isa BacklashDogClutch{:conserving}
        @test backlash.dog_a.linkage_viscous_N_s_m == 50.0
        @test backlash.dog_b.linkage_viscous_N_s_m == 50.0
        @test backlash.dog_a.direction_sign == -1.0
        @test backlash.dog_b.direction_sign == 1.0
        @test backlash.dog_a.initial_angle_rad == 0.1
        @test backlash.dog_b.initial_angle_rad == 0.2
        # dynamicmodal의 engaged와 disengaged 점성은 반으로 나누지 않는다.
        modal = DoubleSidedSynchronizer(; dog_model=:dynamicmodal)
        @test modal.dog_a isa ModalDogClutch
        @test modal.dog_a.engaged_viscous_N_s_m == 100.0
        @test modal.dog_b.engaged_viscous_N_s_m == 100.0
        @test modal.dog_a.disengaged_viscous_N_s_m == 50.0
        @test modal.dog_b.disengaged_viscous_N_s_m == 50.0
        @test modal.dog_a.direction_sign == -1.0
        @test modal.dog_b.direction_sign == 1.0
        @test !modal.dog_a.back_stop
        @test !modal.dog_b.back_stop

        # 처음 상태 (Synchronizer): clutch dog는 :locked에서만 잠김 표시, cone은 :cone_locked와 :locked에서 잠김이다.
        # 잠긴 cone은 처음 위치가 gap 3 mm 이상이어야 한다.
        state_cases = ((:unlocked, false, false, 0.0), (:cone_locked, false, true, 0.0035),
            (:locked, true, true, 0.0035))
        for (initial_state, dog_engaged, cone_locked, cone_x) in state_cases
            clutch = Synchronizer(; initial_state, dog_initial_position_m=0.004, cone_initial_position_m=cone_x)
            @test clutch.dog.initial_engaged == dog_engaged
            @test clutch.cone.initial_locked == cone_locked
        end
        # backlash와 dynamicmodal dog는 잠김 표시가 없다. :locked와 :cone_locked의 dog와 처음 모드가 같다.
        for dog_model in (:backlash, :dynamicmodal)
            locked = Synchronizer(; dog_model, initial_state=:locked, dog_initial_position_m=0.004,
                cone_initial_position_m=0.0035)
            cone_locked = Synchronizer(; dog_model, initial_state=:cone_locked, dog_initial_position_m=0.004,
                cone_initial_position_m=0.0035)
            @test initial_mode(locked.dog) == initial_mode(cone_locked.dog)
            @test locked.dog == cone_locked.dog
            @test locked.cone.initial_locked
            @test cone_locked.cone.initial_locked
        end

        # 처음 상태 (Double-Sided): 다섯 상태의 dog A, dog B, cone A, cone B 잠김이다.
        # 잠긴 cone A는 X0 ≤ −3 mm (direction negative), 잠긴 cone B는 X0 ≥ 3 mm이어야 한다. dog X0는 0이다.
        double_cases = (
            (:locked_a, (true, false, true, false), -0.0035),
            (:cone_locked_a, (false, false, true, false), -0.0035),
            (:unlocked, (false, false, false, false), 0.0),
            (:cone_locked_b, (false, false, false, true), 0.0035),
            (:locked_b, (false, true, false, true), 0.0035),
        )
        for (initial_state, expected, cone_x) in double_cases
            double = DoubleSidedSynchronizer(; initial_state, cone_initial_position_m=cone_x)
            @test double.dog_a.initial_engaged == expected[1]
            @test double.dog_b.initial_engaged == expected[2]
            @test double.cone_a.initial_locked == expected[3]
            @test double.cone_b.initial_locked == expected[4]
        end
    end

    @testset "4. 검사 오류" begin
        @test_throws ArgumentError("dog_model must be :clutch, :backlash or :dynamicmodal") Synchronizer(;
            dog_model=:rigid)
        @test_throws ArgumentError("initial_state must be :unlocked, :cone_locked or :locked") Synchronizer(;
            initial_state=:open)
        @test_throws ArgumentError("dog_ring_hub_gap_m must exceed cone_ring_hub_gap_m") Synchronizer(;
            dog_ring_hub_gap_m=0.003)
        @test_throws ArgumentError("dog_ring_hub_gap_m must exceed cone_ring_hub_gap_m") Synchronizer(;
            dog_ring_hub_gap_m=0.002)
        @test_throws ArgumentError("cone_ring_hub_gap_m must be positive") Synchronizer(; cone_ring_hub_gap_m=0)
        @test_throws ArgumentError("cone_ring_hub_gap_m must be positive") Synchronizer(; cone_ring_hub_gap_m=-0.001)
        @test_throws ArgumentError("dog_stop_stiffness_N_m must be positive") Synchronizer(;
            dog_stop_stiffness_N_m=0)
        @test_throws ArgumentError("cone_stop_stiffness_N_m must be positive") Synchronizer(;
            cone_stop_stiffness_N_m=0)
        @test_throws ArgumentError("dog_stop_damping_N_s_m must be positive") Synchronizer(;
            dog_stop_damping_N_s_m=0)
        @test_throws ArgumentError("cone_stop_damping_N_s_m must be positive") Synchronizer(;
            cone_stop_damping_N_s_m=0)
        @test_throws ArgumentError("dog_linkage_viscous_N_s_m must be nonnegative") Synchronizer(;
            dog_linkage_viscous_N_s_m=-1)
        @test_throws ArgumentError("peak must be positive") Synchronizer(; peak_force_N=0)
        @test_throws ArgumentError("peak must be positive") Synchronizer(; peak_force_N=-5)
        @test_throws ArgumentError("notch width must be positive") Synchronizer(; notch_width_m=0)
        @test_throws ArgumentError("peak_force_N must be finite") Synchronizer(; peak_force_N=NaN)
        @test_throws ArgumentError("notch_width_m must be finite") Synchronizer(; notch_width_m=Inf)
        @test_throws ArgumentError("engagement_speed_rad_s must not be NaN") Synchronizer(;
            engagement_speed_rad_s=NaN)
        # 검사는 dog 모델과 상관없이 한다 (Simscape와 같다).
        for dog_model in (:backlash, :dynamicmodal)
            @test_throws ArgumentError Synchronizer(; dog_model, dog_stop_stiffness_N_m=0)
            @test_throws ArgumentError Synchronizer(; dog_model, dog_ring_hub_gap_m=0.003)
        end
        # 하위 부품 생성자의 검사는 그 문장 그대로 나온다.
        @test_throws ArgumentError("tooth_count must be an integer of at least 1") Synchronizer(;
            dog_model=:backlash, tooth_count=0)
        @test_throws ArgumentError("max_torque_N_m must be positive") Synchronizer(; max_torque_N_m=0)
        @test_throws ArgumentError("inner_diameter_m must be positive") Synchronizer(; inner_diameter_m=0)
        # Inf 속도는 오류가 아니다 (막힘이 없다).
        @test Synchronizer(; engagement_speed_rad_s=Inf) isa Synchronizer
        @test Synchronizer(; dog_model=:backlash, engagement_speed_rad_s=Inf) isa Synchronizer
        # 검수: dynamicmodal의 결합 속도 문턱도 Inf를 받는다 (ModalDogClutch와 같다: 속도 조건 없음).
        @test Synchronizer(; dog_model=:dynamicmodal, engagement_threshold_rad_s=Inf) isa Synchronizer
        @test_throws ArgumentError("engagement_threshold_rad_s must not be NaN") Synchronizer(;
            engagement_threshold_rad_s=NaN)

        # Double-Sided.
        @test_throws ArgumentError("dog_model must be :clutch, :backlash or :dynamicmodal") DoubleSidedSynchronizer(;
            dog_model=:rigid)
        @test_throws ArgumentError(
            "initial_state must be :locked_a, :cone_locked_a, :unlocked, :cone_locked_b or :locked_b") DoubleSidedSynchronizer(;
            initial_state=:locked)
        @test_throws ArgumentError("dog_ring_hub_gap_m must exceed cone_ring_hub_gap_m") DoubleSidedSynchronizer(;
            dog_ring_hub_gap_m=0.003)
        @test_throws ArgumentError("cone_ring_hub_gap_m must be positive") DoubleSidedSynchronizer(;
            cone_ring_hub_gap_m=0)
        @test_throws ArgumentError("peak must be positive") DoubleSidedSynchronizer(; peak_force_N=0)
        @test_throws ArgumentError("dog_linkage_viscous_N_s_m must be nonnegative") DoubleSidedSynchronizer(;
            dog_linkage_viscous_N_s_m=-1)
        @test DoubleSidedSynchronizer(; engagement_speed_rad_s=Inf) isa DoubleSidedSynchronizer
        # 잠긴 cone A의 처음 위치가 0이면 ConeClutch가 오류를 낸다.
        @test_throws ArgumentError("initial position must reach the ring gap when the clutch starts locked") DoubleSidedSynchronizer(;
            initial_state=:locked_a)
        @test_throws ArgumentError("initial position must reach the ring gap when the clutch starts locked") DoubleSidedSynchronizer(;
            initial_state=:cone_locked_b)
        # dog A는 direction negative라서 dog 처음 위치 0.004 m는 뒤 멈춤 뒤쪽이다.
        @test_throws ArgumentError("initial position must not be behind the back stop (dir * initial_position_m >= 0)") DoubleSidedSynchronizer(;
            dog_initial_position_m=0.004)
    end

    @testset "5. 손 조립과 같음" begin
        # 합성 부품과 손 조립 (하위 부품과 안쪽 마디 sync/sc)은 시각, 출력, 사건 목록이 ==로 같다.
        methods = (
            DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
            NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11),
        )
        for name in SYNCHRONIZER_FIXTURE_MODELS
            for method in methods
                composite = simulate(build_synchronizer_system(name), method; t_end=SYNCHRONIZER_END_S,
                    n_steps=SYNCHRONIZER_STEPS)
                hand = simulate(build_synchronizer_system(name; assembly=:hand), method; t_end=SYNCHRONIZER_END_S,
                    n_steps=SYNCHRONIZER_STEPS)
                @test composite.t == hand.t
                @test synchronizer_outputs(composite, name) == synchronizer_outputs(hand, name)
                @test composite.events == hand.events
                @test composite == hand
            end
        end
    end

    @testset "6. 기준해와 사건 수" begin
        # DOPRI5 rtol 1e-10: 손 조립 DOPRI5 rtol 1e-13 기준해의 상대 오차 한계 (명세 B1, rtol 1e-10 칸)와 사건 수다.
        cases = (
            ("SY1", 4e-10, 47), ("SY2", 4e-9, 55), ("SY3", 5e-10, 29), ("SY4", 8e-10, 44), ("SY5", 8e-9, 30),
            ("SY6", 3e-10, 12), ("DS1", 4e-9, 50), ("DS2", 7e-10, 63), ("DS3", 7e-10, 51),
        )
        for (name, reference_limit, expected_events) in cases
            result = simulate(build_synchronizer_system(name), accurate_method; t_end=SYNCHRONIZER_END_S,
                n_steps=SYNCHRONIZER_STEPS)
            outputs = synchronizer_outputs(result, name)
            error = synchronizer_relative_error(outputs, synchronizer_reference(name))
            @test error <= reference_limit
            @test length(result.events) == expected_events
        end
    end

    @testset "7. 희소와 조밀" begin
        for name in SYNCHRONIZER_FIXTURE_MODELS
            sparse_result = simulate(build_synchronizer_system(name; linear_solver=:sparse), accurate_method;
                t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
            dense_result = simulate(build_synchronizer_system(name; linear_solver=:dense), accurate_method;
                t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
            sparse_outputs = synchronizer_outputs(sparse_result, name)
            dense_outputs = synchronizer_outputs(dense_result, name)
            scale = max(1.0, maximum(abs, dense_outputs))
            @test maximum(abs, sparse_outputs .- dense_outputs) <= 1e-10 * scale
            @test abs(length(sparse_result.events) - length(dense_result.events)) <= 1
        end
    end

    @testset "8. CLI 예제와 키" begin
        # 예제는 SY1이다.
        api_result = simulate(build_synchronizer_system("SY1"), example_method; t_end=3.0, n_steps=100)
        @test run_case(load_case(example_path)) == api_result

        # 알 수 없는 값은 오류다.
        @test_throws ArgumentError("unknown Synchronizer model rigid; available: clutch, backlash, dynamicmodal") NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "model" => "rigid"))
        @test_throws ArgumentError("unknown Synchronizer initial state lockedA; available: unlocked, coneLocked, locked") NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "initial_state_locked" => "lockedA"))
        @test_throws ArgumentError("unknown Synchronizer initial state locked_a; available: unlocked, coneLocked, locked") NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "initial_state_locked" => "locked_a"))
        @test_throws ArgumentError("unknown Double-Sided Synchronizer initial state locked; available: lockedA, coneLockedA, unlocked, coneLockedB, lockedB") NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "initial_state_locked" => "locked"))
        @test_throws ArgumentError("unknown Synchronizer model rigid; available: clutch, backlash, dynamicmodal") NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "model" => "rigid"))
        # 열 포트 키와 w_tol은 받지 않는다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "friction_model" => "1"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "thermal_mass" => 1.0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "T_init" => 300.0))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "w_tol" => 0.1))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "friction_model" => "1"))
        # Double-Sided에는 direction, back_stop, init_rel_angle 키가 없다. Synchronizer에는 init_rel_angle_A가 없다.
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "direction" => "positive"))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "back_stop" => true))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "double_sided_synchronizer", "init_rel_angle" => 0.1))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "init_rel_angle_A" => 0.1))
        # 키 없이 type만 적으면 기본 부품이다.
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(Dict("type" => "synchronizer")),
            Synchronizer())
        @test sync_test_same_composite(
            NuriNetwork.network_component_from_params(Dict("type" => "double_sided_synchronizer")),
            DoubleSidedSynchronizer())

        # 모든 키는 API 키워드로 옮겨진다 (clutch, direction negative, 처음 locked).
        clutch_params = Dict("type" => "synchronizer", "model" => "clutch", "d_o" => 0.16, "d_i" => 0.09,
            "theta" => 0.2, "mu_static" => 0.4, "mu_coulomb" => 0.25, "force_min" => 2.0, "radius" => 0.06,
            "max_torque" => 800.0, "peak_force" => 400.0, "width" => 0.004, "detent_visc_fric_transl" => 0.2,
            "friction_ratio" => 0.02, "v_thr" => 0.06, "engagement_speed" => 3.0,
            "dog_clutch_ring_hub_gap" => 0.006, "engagement_overlap" => 0.002, "tooth_height" => 0.012,
            "cone_clutch_ring_hub_gap" => 0.002, "dog_clutch_transl_stiffness" => 2e6,
            "cone_clutch_transl_stiffness" => 3e6, "dog_clutch_transl_damping" => 2e3,
            "cone_clutch_transl_damping" => 3e3, "dog_clutch_visc_fric_transl" => 80.0,
            "initial_state_locked" => "locked", "dog_clutch_init_pos" => -0.012,
            "cone_clutch_init_pos" => -0.0035, "direction" => "negative", "back_stop" => false)
        clutch_api = Synchronizer(; dog_model=:clutch, outer_diameter_m=0.16, inner_diameter_m=0.09,
            cone_half_angle_rad=0.2, static_coefficient=0.4, kinetic_coefficient=0.25, threshold_force_N=2.0,
            mean_radius_m=0.06, max_torque_N_m=800.0, peak_force_N=400.0, notch_width_m=0.004,
            detent_viscous_N_s_m=0.2, friction_ratio=0.02, threshold_velocity_m_s=0.06,
            engagement_speed_rad_s=3.0, dog_ring_hub_gap_m=0.006, engagement_overlap_m=0.002,
            tooth_height_m=0.012, cone_ring_hub_gap_m=0.002, dog_stop_stiffness_N_m=2e6,
            cone_stop_stiffness_N_m=3e6, dog_stop_damping_N_s_m=2e3, cone_stop_damping_N_s_m=3e3,
            dog_linkage_viscous_N_s_m=80.0, initial_state=:locked, dog_initial_position_m=-0.012,
            cone_initial_position_m=-0.0035, direction=:negative, back_stop=false)
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(clutch_params), clutch_api)
        # 같은 키로 initial_state_locked만 coneLocked와 unlocked로 바꾼 부품이 같은 방식으로 옮겨진다.
        cone_locked_params = merge(clutch_params, Dict("initial_state_locked" => "coneLocked"))
        cone_locked_api = Synchronizer(; dog_model=:clutch, outer_diameter_m=0.16, inner_diameter_m=0.09,
            cone_half_angle_rad=0.2, static_coefficient=0.4, kinetic_coefficient=0.25, threshold_force_N=2.0,
            mean_radius_m=0.06, max_torque_N_m=800.0, peak_force_N=400.0, notch_width_m=0.004,
            detent_viscous_N_s_m=0.2, friction_ratio=0.02, threshold_velocity_m_s=0.06,
            engagement_speed_rad_s=3.0, dog_ring_hub_gap_m=0.006, engagement_overlap_m=0.002,
            tooth_height_m=0.012, cone_ring_hub_gap_m=0.002, dog_stop_stiffness_N_m=2e6,
            cone_stop_stiffness_N_m=3e6, dog_stop_damping_N_s_m=2e3, cone_stop_damping_N_s_m=3e3,
            dog_linkage_viscous_N_s_m=80.0, initial_state=:cone_locked, dog_initial_position_m=-0.012,
            cone_initial_position_m=-0.0035, direction=:negative, back_stop=false)
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(cone_locked_params),
            cone_locked_api)

        # backlash 키.
        backlash_params = Dict("type" => "synchronizer", "model" => "backlash", "n_teeth" => 8,
            "clutch_backlash" => 0.1, "clutch_stiffness" => 2e7, "clutch_damping" => 200.0, "fric_coeff" => 0.1,
            "init_rel_angle" => 0.05, "radius" => 0.06, "engagement_speed" => 4.0)
        backlash_api = Synchronizer(; dog_model=:backlash, tooth_count=8, backlash_rad=0.1,
            stiffness_N_m_rad=2e7, damping_N_m_s_rad=200.0, tooth_friction_coefficient=0.1,
            initial_angle_rad=0.05, mean_radius_m=0.06, engagement_speed_rad_s=4.0)
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(backlash_params), backlash_api)

        # dynamicmodal 키.
        modal_params = Dict("type" => "synchronizer", "model" => "dynamicmodal", "w_threshold" => 0.7,
            "engaged_fric_transl" => 120.0, "disengaged_fric_transl" => 60.0, "v_tol" => 0.2, "f_tol" => 0.002,
            "engagement_block_stiffness" => 2e7, "engagement_block_damping" => 400.0)
        modal_api = Synchronizer(; dog_model=:dynamicmodal, engagement_threshold_rad_s=0.7,
            engaged_viscous_N_s_m=120.0, disengaged_viscous_N_s_m=60.0, velocity_tolerance_m_s=0.2,
            force_tolerance_N=0.002, block_stiffness_N_m=2e7, block_damping_N_s_m=400.0)
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(modal_params), modal_api)

        # engagement_speed는 Inf를 받는다.
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(
            Dict("type" => "synchronizer", "engagement_speed" => Inf)), Synchronizer(; engagement_speed_rad_s=Inf))

        # Double-Sided 키: init_rel_angle_A, init_rel_angle_B, 처음 상태 표 (coneLockedB).
        double_params = Dict("type" => "double_sided_synchronizer", "model" => "backlash",
            "initial_state_locked" => "coneLockedB", "init_rel_angle_A" => 0.05, "init_rel_angle_B" => 0.07,
            "cone_clutch_init_pos" => 0.0035, "dog_clutch_visc_fric_transl" => 60.0)
        double_api = DoubleSidedSynchronizer(; dog_model=:backlash, initial_state=:cone_locked_b,
            initial_angle_a_rad=0.05, initial_angle_b_rad=0.07, cone_initial_position_m=0.0035,
            dog_linkage_viscous_N_s_m=60.0)
        @test sync_test_same_composite(NuriNetwork.network_component_from_params(double_params), double_api)
        for (case_name, expected_state) in (("lockedA", :locked_a), ("coneLockedA", :cone_locked_a),
                ("unlocked", :unlocked), ("coneLockedB", :cone_locked_b), ("lockedB", :locked_b))
            params = Dict{String, Any}("type" => "double_sided_synchronizer", "initial_state_locked" => case_name)
            if case_name in ("lockedA", "coneLockedA")
                params["cone_clutch_init_pos"] = -0.0035
            elseif case_name in ("coneLockedB", "lockedB")
                params["cone_clutch_init_pos"] = 0.0035
            end
            cone_x = get(params, "cone_clutch_init_pos", 0.0)
            expected = DoubleSidedSynchronizer(; initial_state=expected_state, cone_initial_position_m=cone_x)
            @test sync_test_same_composite(NuriNetwork.network_component_from_params(params), expected)
        end

        # SY3 (dynamicmodal)을 키를 적은 케이스 글로 풀면 API와 같은 결과를 낸다.
        ramp_load = [(:ramp, 0.0, 800.0), (:ramp, 0.9, -800.0), (:step, 2.0, -1500.0)]
        sy3_text = sync_test_single_case_text(["model = \"dynamicmodal\""], (20.0, 0.0), ramp_load)
        sy3_api = simulate(build_synchronizer_system("SY3"), example_method; t_end=3.0, n_steps=100)
        @test run_case(sync_test_case_from_text(sy3_text)) == sy3_api

        # SY6 (clutch, coneLocked, dog 4.2 mm, cone 3.5 mm)도 같다.
        cone_locked_load = [(:step, 0.0, 450.0), (:ramp, 0.5, 800.0), (:ramp, 0.8, -800.0)]
        sy6_fields = ["model = \"clutch\"", "initial_state_locked = \"coneLocked\"", "dog_clutch_init_pos = 0.0042",
            "cone_clutch_init_pos = 0.0035"]
        sy6_text = sync_test_single_case_text(sy6_fields, (10.0, 10.0), cone_locked_load)
        sy6_api = simulate(build_synchronizer_system("SY6"), example_method; t_end=3.0, n_steps=100)
        @test run_case(sync_test_case_from_text(sy6_text)) == sy6_api

        # DS2 (Double-Sided, backlash)도 같다.
        double_load = [(:ramp, 0.0, 800.0), (:ramp, 0.9, -800.0), (:step, 1.5, -1500.0), (:step, 2.5, 780.0)]
        ds2_text = sync_test_double_case_text(["model = \"backlash\""], (20.0, 0.0, -10.0), double_load)
        ds2_api = simulate(build_synchronizer_system("DS2"), example_method; t_end=3.0, n_steps=100)
        @test run_case(sync_test_case_from_text(ds2_text)) == ds2_api
    end
end
