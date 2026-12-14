function model = ab_rotational_models(name)
% 작업 057a: 각도 기반 (AB) 회전 블록 시험 모델 A1~A3의 매개변수와 Simscape 블록 목록.
% 절점 0 = Rotational World (AB). 'm1' 같은 이름은 기존 회전 영역 절점이다 ('mref' = 기존 영역 기준).
% 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍), left (B 절점), right (F 또는 R 절점),
%   input (입력 신호 번호 또는 0), outputs (센서 출력 번호 목록, 아래쪽 포트를 왼쪽부터).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> S(t) = A sin(2π f t + φ) + b.
% 시작값은 모두 High 목표로 고정한다. 기록 시각 0..5 s, 201개.

R = 'Rotational/Elements/';
P = 'Rotational/Sources/';
N = 'Rotational/Sensors/';
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
model.name = name;
model.t_end = 5;
model.n_out = 201;
switch name
    case 'A1'
        model.p = struct('k1', 50, 'u1', 0.1, 'phi1', 0.25, 'J1', 0.2, 'spacer', 0.3, 'b1', 0.4, ...
            'k2', 20, 'u2', -0.05, 'phi2', 0.1, 'J3', 0.1, 'w3', 1.0, 'b2', 0.3);
        p = model.p;
        model.inputs = [0.5 0 0.5 0; 0.2 0.05 0.3 0.5];
        model.blocks = {
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k1)}, high('theta_rel', p.phi1), high('theta_rel_unloaded', p.u1)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J1)}, high('w', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spacer (AB)'], 'params', {high('theta_rel', p.spacer)}, 'left', 2, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [N 'Torque Sensor (AB)'], 'params', {{}}, 'left', 3, 'right', 4, 'input', 0, 'outputs', 3)
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {[{'damping', num2str(p.b1)}, high('theta_rel', -(p.phi1 + p.spacer))]}, 'left', 4, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [P 'External Torque Source (AB)'], 'params', {{}}, 'left', [], 'right', 3, 'input', 1, 'outputs', [])
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k2)}, high('theta_rel', p.phi2), high('theta_rel_unloaded', p.u2)]}, 'left', 4, 'right', 5, 'input', 0, 'outputs', [])
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J3)}, high('w', p.w3)]}, 'left', 5, 'right', 6, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {{'damping', num2str(p.b2)}}, 'left', 5, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [P 'Torque Actuator (AB)'], 'params', {{}}, 'left', 1, 'right', 5, 'input', 2, 'outputs', [])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 5, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'velocity_port', 'false'}}, 'left', 1, 'right', 5, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'w5', 'theta5', 'torque34', 'theta15'};
    case 'A2'
        model.p = struct('b3', 0.1, 'k3', 30, 'ira', 0.2, 'Bin', 0.05, 'J', 0.1, 'b_old', 0.2, ...
            'k4', 15, 'phi4', 0.1, 'b4', 0.05);
        p = model.p;
        model.inputs = [2 0 0.25 0; 0.5 0 0.4 pi / 2];
        model.blocks = {
            struct('lib', [P 'Angular Velocity Actuator (AB)'], 'params', {{}}, 'left', 0, 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {[{'damping', num2str(p.b3)}, high('theta_rel', 0)]}, 'left', 0, 'right', 1, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k3)}, high('theta_rel_unloaded', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [R 'Initial Relative Angle (AB)'], 'params', {high('theta_rel', p.ira)}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Inerter (AB)'], 'params', {[{'inertance', num2str(p.Bin)}, high('w_rel', 0)]}, 'left', 2, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', 'Rotational/Utilities/Interface (AB-Rotational)', 'params', {{}}, 'left', 2, 'right', 'm1', 'input', 0, 'outputs', [])
            struct('lib', 'Mechanical/Rotational Elements/Inertia', 'params', {{'inertia', num2str(p.J), 'w_specify', 'on', 'w_priority', 'High', 'w', '0'}}, 'left', 'm1', 'right', [], 'input', 0, 'outputs', [])
            struct('lib', 'Mechanical/Rotational Elements/Rotational Damper', 'params', {{'D', num2str(p.b_old)}}, 'left', 'm1', 'right', 'mref', 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k4)}, high('theta_rel', p.phi4), high('theta_rel_unloaded', 0)]}, 'left', 2, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [N 'Torque Sensor (AB)'], 'params', {{}}, 'left', 3, 'right', 4, 'input', 0, 'outputs', 3)
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {[{'damping', num2str(p.b4)}, high('theta_rel', p.ira + p.phi4)]}, 'left', 0, 'right', 4, 'input', 0, 'outputs', [])
            struct('lib', [P 'External Angular Velocity Source (AB)'], 'params', {{}}, 'left', [], 'right', 4, 'input', 2, 'outputs', [])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{}}, 'left', 1, 'right', 4, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'w41', 'theta41', 'torque34', 'theta2'};
    case 'A3'
        model.p = struct('J', 0.5, 'w0', 3, 'b', 0.05, 'wrap', -pi);
        p = model.p;
        model.inputs = [0.3 0.4 0.2 0];
        model.blocks = {
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J)}, high('w', p.w0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [P 'Torque Actuator (AB)'], 'params', {{}}, 'left', 0, 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {[{'damping', num2str(p.b)}, high('theta_rel', 0)]}, 'left', 1, 'right', 0, 'input', 0, 'outputs', [])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'wrap_angle', 'true', 'wrap_value', num2str(p.wrap, 17)}}, 'left', [], 'right', 1, 'input', 0, 'outputs', [1 2])
            };
        model.output_names = {'w1', 'theta1_wrapped'};
    otherwise
        error('unknown model %s', name);
end
end
