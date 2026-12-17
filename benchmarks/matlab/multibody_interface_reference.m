function multibody_interface_reference(output_folder)
% 작업 060b: MI1, MI2 (수레-진자와 1D 회로망)의 독립 기준해. 손으로 유도한 운동 방정식을 ode89로 푼다.
% 수레 질량 M = 4 kg, 막대 m = 2 kg, 막대 중심까지 a = 0.5 m, 막대 중심 관성 Ic = m (1^2 + 0.1^2)/12.
%   (M + m) x" - m a sin(q) q" = f + m a cos(q) q'^2
%   -m a sin(q) x" + (Ic + m a^2) q" = t - m g a cos(q)
% MI1: f = k (s1 - s) + d (v1 - v) 꼴의 스프링·감쇠 힘, m1 v1' = F - f. 회전도 같다.
% MI2: 걸러진 속도 vf' = (v - vf)/tau, f = F - d vf - m1 vf'. 회전도 같다.
% 출력 열: t_s, x, q, v, w, f, t, 질량 속도, 관성 각속도.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
times = linspace(0, 4, 201);
options = odeset('RelTol', 1e-13, 'AbsTol', 1e-15);
for name = {'MI1', 'MI2'}
    if strcmp(name{1}, 'MI1')
        % 상태: x, q, v, w, v1, w1, 스프링 변형 (s1 - s), (q1 - q)
        start = [0.1; -0.8; 0.4; 1.5; 0; 0; 0; 0];
    else
        % 상태: x, q, v, w, vf, wf
        start = [0.1; -0.8; 0.4; 1.5; 0.4; 1.5];
    end
    [~, states] = ode89(@(t, y) rates(t, y, name{1}), times, start, options);
    table = zeros(numel(times), 9);
    for index = 1:numel(times)
        y = states(index, :)';
        [~, f, torque] = rates(times(index), y, name{1});
        table(index, :) = [times(index), y(1:4)', f, torque, y(5), y(6)];
    end
    file_id = fopen(fullfile(output_folder, ['multibody_interface_reference_' name{1} '.csv']), 'w');
    fprintf(file_id, 't_s,x_m,q_rad,v_m_s,w_rad_s,f_N,t_N_m,mass_v_m_s,inertia_w_rad_s\n');
    fprintf(file_id, [repmat('%.17e,', 1, 8) '%.17e\n'], table');
    fclose(file_id);
end
end

function [dy, f, torque] = rates(t, y, name)
force_source = 20 * sin(5 * t);
torque_source = 6 * sin(3 * t + 0.5);
v = y(3);
w = y(4);
if strcmp(name, 'MI1')
    f = 300 * y(7) + 5 * (y(5) - v);
    torque = 40 * y(8) + 0.5 * (y(6) - w);
    network = [(force_source - f) / 1.5; (torque_source - torque) / 0.3; y(5) - v; y(6) - w];
else
    filtered_rate = [(v - y(5)); (w - y(6))] / 1e-3;
    f = force_source - 5 * y(5) - 1.5 * filtered_rate(1);
    torque = torque_source - 0.5 * y(6) - 0.3 * filtered_rate(2);
    network = filtered_rate;
end
cart = 4;
rod = 2;
arm = 0.5;
coupling = -rod * arm * sin(y(2));
pivot_inertia = rod * (1 + 0.01) / 12 + rod * arm^2;
mass_matrix = [cart + rod, coupling; coupling, pivot_inertia];
right_side = [f + rod * arm * cos(y(2)) * w^2; torque - rod * 9.80665 * arm * cos(y(2))];
dy = [v; w; mass_matrix \ right_side; network];
end
