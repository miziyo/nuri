function ode15s_stop_check()
% ode15s 순간 충돌 실행이 왜 일찍 끝나는지 본다: 이벤트를 놓쳤는가, 멈춤 속도에 일찍 닿았는가.
g = 9.81; mu = 0.9; v_rest = 1e-10;
f = @(t, y) [y(2); -g - 0.002 * y(2) * abs(y(2))];
for tol = [1e-4 1e-8]
    opts = odeset('RelTol', tol, 'AbsTol', tol, 'Events', @ground);
    t0 = 0; y = [10; 0]; n = 0; reason = 'end time';
    while t0 < 30
        sol = ode15s(f, [t0 30], y, opts);
        if isempty(sol.ie)
            reason = sprintf('no event until t = %.3f, x(end) = %.3e', sol.x(end), sol.y(1, end));
            break
        end
        n = n + 1; t0 = sol.xe(end); y = [0; -mu * sol.ye(2, end)];
        if y(2) < v_rest
            reason = sprintf('rest: v = %.3e at t = %.6f', y(2), t0);
            break
        end
    end
    fprintf('tol %.0e: %d bounces, %s\n', tol, n, reason);
end
end
function [value, terminal, direction] = ground(~, y)
value = y(1); terminal = 1; direction = -1;
end
