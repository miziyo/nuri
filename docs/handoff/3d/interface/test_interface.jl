using LinearAlgebra, TOML, Test
include(joinpath(pwd(),"run.jl"))
const Fields = NuriIntegrated.F

# x=0 계면, 양쪽 온도장은 연속이고 법선 기울기는 다르다.
function check_affine()
    points = [(-1.,0.),(0.,0.),(0.,1.),(-1.,1.),(1.,0.),(1.,1.)]
    fluid = [(1,2,3),(1,3,4)]
    solid = [(2,5,6),(2,6,3)]
    edges = [(2,3)]
    temp = [300+3y+(x<0 ? 4x : 2x) for (x,y) in points]
    flux(tris,values,k) = only(Fields.wall_projected_gradient(points,tris,values,edges,k).flux)
    @test flux(fluid,temp,0.3) ≈ 1.2
    @test flux(solid,temp,0.6) ≈ 1.2
    @test flux(solid,fill(300.,6),0.6)==0.
    # 벽만 바꿔 의도적으로 열유속 불일치를 만든다. 양쪽을 강제 일치시키면 실패한다.
    temp[5:6] .+= 2
    @test flux(fluid,temp,0.3) ≈ 1.2
    @test flux(solid,temp,0.6) ≈ 2.4
    @test flux(solid,600 .- temp,0.6) ≈ -2.4
    @test flux(solid,temp .+ 1024,0.6) ≈ 2.4
    @test only(Fields.wall_projected_gradient(points,solid,temp,[(3,2)],0.6).flux) ≈ -2.4
end

# T = 300 + x² - y² + xy 는 조화함수다. x=1의 단위 길이에서 ∫ ∂ₓT dy = 2.5.
function harmonic(count)
    points = [(i/count,j/count) for j in 0:count for i in 0:count]
    temp = [300+x^2-y^2+x*y for (x,y) in points]
    node(i,j) = 1+i+j*(count+1)
    edges = [(node(count,j),node(count,j+1)) for j in 0:count-1]
    cells = NTuple{3,Int}[]
    for j in 0:count-1, i in 0:count-1
        push!(cells,(node(i,j),node(i+1,j),node(i+1,j+1)))
        push!(cells,(node(i,j),node(i+1,j+1),node(i,j+1)))
    end
    projected = Fields.wall_projected_gradient(points,cells,temp,edges,1.)
    @test projected.residual<1e-10
    return sum(projected.flux)/count
end

function check_orders(label,values,reference)
    errors = abs.(values./reference.-1)
    orders = log2.(errors[1:2]./errors[2:3])
    println(label," values=",values," relative_errors=",errors," orders=",orders)
    @test all(isfinite,orders)
    @test all(orders.>0)
end

# 약형 반력과 독립인 외주 길이 56 mm, 외벽 열유속 50 W/m²를 쓴다.
function check_corner(levels,label)
    reference = 0.056*50
    for side in ("fluid","solid")
        raw = [row["gradient_"*side*"_W_m"] for row in levels]
        recovered = [row["projected_"*side*"_W_m"] for row in levels]
        println(label," ",side," raw=",raw)
        check_orders(label*" "*side,recovered,reference)
        @test abs(last(recovered)-reference)<abs(last(raw)-reference)
    end
    for row in levels
        @test abs(row["outlet_interface_W_m"]/reference-1)<1e-8
        @test row["projection_relative"]<1e-10
        @test row["max_balance_relative"]<=1e-8
        @test row["max_contact_relative"]<=1e-8
        @test row["max_linear_relative"]<=1e-10
        for key in ("heat_input_W","solid_to_interface_W","interface_to_fluid_W","enthalpy_change_W")
            @test abs(row[key]/0.448-1)<1e-8
        end
    end
end

function check_stations(thermal)
    # 분할 구간의 차분도 검사해 누적 오차의 상쇄를 구별한다.
    prior = zeros(4)
    worst = 0.
    for row in thermal.history
        current = collect(row[7:10])
        input = 0.448/length(thermal.history)
        worst = max(worst,maximum(abs.((current.-prior)./input.-1)))
        prior = current
    end
    @test worst<1e-8
    println("layers=",thermal.row["layers"]," steps=",length(thermal.history)," worst_interval=",worst)
end

function inspect_corner()
    path = joinpath("examples","wallcht3d","corner.toml")
    data = TOML.parsefile(path)
    result = Fields.solve_wallcht3d(path,data)
    @test result.ok
    @test !result.checks["local_certified"]
    rows = [level["thermal"] for level in result.checks["levels"]]
    check_corner(rows,"joint")
    # 기준본에서 보존한 기존 직접 미분값. 온도장과 과거 진단이 바뀌지 않아야 한다.
    @test [row["gradient_fluid_W_m"] for row in rows] ≈ [2.751192754121235,2.8113461826729678,2.8150991761878026]
    @test [row["gradient_solid_W_m"] for row in rows] ≈ [2.688630463539079,2.750210704389333,2.7777424651774805]
    cfg = Fields.wall_settings(data)
    offset = Fields.wall_offset(result.g,cfg.body)
    corners = Fields.reflex_vertices(result.g)
    mesh = Fields.profile_initial(result.g)
    fixed = Dict{String,Any}[]
    for level in 1:3
        if level>1
            mesh = Fields.profile_refine(mesh)
        end
        mesh = Fields.graded_section(mesh,corners,2)
        flow = Fields.shear_level(mesh,result.g,result.f,corners)
        joint = Fields.wall_temperature(flow,result.g,result.f,cfg,offset,2^level,24*2^(level-1))
        check_stations(joint)
        @test joint.row==rows[level]
        thermal = level==3 ? joint : Fields.wall_temperature(flow,result.g,result.f,cfg,offset,2^level,96)
        check_stations(thermal)
        push!(fixed,thermal.row)
        # 절대온도와 좌표에서 다시 복원한다. 순열이나 반력 배열에 의존하지 않는다.
        strip = thermal.sys.strip
        for (key,cells,k) in (("projected_fluid_W_m",flow.mesh.cells,cfg.k),
                             ("projected_solid_W_m",strip.wallcells,cfg.body.conductivity))
            projected = Fields.wall_projected_gradient(strip.points,reverse(cells),thermal.temperature,flow.mesh.wall,k)
            @test isapprox(dot(projected.flux,flow.lengths),thermal.row[key];rtol=1e-9)
        end
    end
    check_corner(fixed,"fixed96")
end

@testset "WallCHT3D 계면 기울기" begin
    @testset "독립성과 부호" check_affine()
    @testset "조화함수" begin
        values = harmonic.([8,16,32])
        check_orders("harmonic",values,2.5)
        @test abs(last(values)-2.5)<1/32
    end
    @testset "L형 수지와 격자" inspect_corner()
end
