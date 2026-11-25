function [hmax, wmax] = continuous_contact_check(contact_drag, end_time)
% 연속 접촉 모델을 ode45 (1e-13)로 풀어 최대 높이와 최대 눌림을 구한다.
% contact_drag = true이면 접촉 중에도 공기 저항을 둔다 (Modelica 모델의 가설).
g = 9.81; beta = 0.002; k = 1e6; d = 500;
hmax = 10; wmax = [];
t0 = 0; y = [10; 0; 0]; mode = 0;   % mode 0 = 비행, 1 = 접촉
while t0 < end_time
    if mode == 0
        f = @(t, s) [s(2); -g - beta * s(2) * abs(s(2)); -(k / d) * s(3)];
        ev = @(t, s) deal([s(1) + s(3); s(2)], [1; 0], [-1; -1]);
    else
        drag = contact_drag * beta;
        f = @(t, s) [s(2); -g - k * s(1) - d * s(2) - drag * s(2) * abs(s(2)); -s(2)];
        ev = @(t, s) deal([-k * s(1) - d * s(2); s(2)], [1; 0], [-1; 0]);
    end
    opts = odeset('RelTol', 1e-13, 'AbsTol', 1e-15, 'Events', @(t, s) event_values(ev, t, s));
    [~, ~, te, ye, ie] = ode45(f, [t0 end_time], y, opts);
    for i = 1:numel(ie)
        if ie(i) == 2
            % v = 0: 가속도의 부호로 극대와 극소를 나눈다
            s = ye(i, :)';
            a = f(te(i), s);
            if a(2) < 0
                hmax(end + 1) = s(1); %#ok<AGROW>
            elseif mode == 1
                wmax(end + 1) = s(3); %#ok<AGROW>
            end
        end
    end
    if isempty(ie) || ie(end) ~= 1
        break
    end
    t0 = te(end); y = ye(end, :)'; mode = 1 - mode;
    if mode == 0
        y(3) = -y(1);
    end
end
end
function [value, terminal, direction] = event_values(ev, t, s)
[value, terminal, direction] = ev(t, s);
end
