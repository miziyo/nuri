include("reference.jl")
# 순간 충돌 모델의 튐 시각을 저장한다. 멈춤 규칙: 튐 직후 속도 < v_rest이면 그 튐에서 멈춘다.
setprecision(BigFloat, 256) do
    x0 = decimal("10")
    for (name, ball) in (("linear", standard_ball(; drag=zero(BigFloat))), ("drag", standard_ball()))
        times, limit = event_contact_bounces(ball, x0, zero(BigFloat); stop_speed=decimal("1e-10"))
        open("bounces_$(name).csv", "w") do io
            println(io, "index,time_s")
            for (i, t) in enumerate(times)
                println(io, i, ",", string(t)[1:40])
            end
        end
        full = event_contact_bounces(ball, x0, zero(BigFloat))[2]
        println(name, " count=", length(times), " last=", Float64(times[end]), " limit=", string(full)[1:30])
    end
end
