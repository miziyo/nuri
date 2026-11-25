function check_drag_bounces()
% 공기 저항이 있는 순간 충돌 모델을 ode45 (1e-13)로 풀어 닫힌 해와 비교한다.
g = 9.81; beta = 0.002; mu = 0.9;
f = @(t, y) [y(2); -g - beta * y(2)^2 * sign(y(2))];
opts = odeset('RelTol', 1e-13, 'AbsTol', 1e-14, 'Events', @ground);
for v0 = [0 4.39563 4.40523]
    t0 = 0; y = [10; v0]; times = zeros(1, 60);
    for n = 1:60
        [~, ~, te, ye] = ode45(f, [t0 t0 + 100], y, opts);
        times(n) = te(end); y = [0; -mu * ye(end, 2)]; t0 = te(end);
    end
    v = y(2); tail = 2 * v / (g * (1 - mu));
    fprintf('v0=%.5f first=%.15f approx_limit=%.10f\n', v0, times(1), times(60) + tail);
end
end
function [value, terminal, direction] = ground(~, y)
value = y(1); terminal = 1; direction = -1;
end
