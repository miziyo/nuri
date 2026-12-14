function model = ab_pb_actuator_models(name)
% 작업 057d: Relative Angle Actuator (AB), Length Actuator (PB) 시험 모델 R1, R2, L1, L2의 매개변수와 Simscape 블록 목록.
% 절점 0 = World (AB 또는 PB). 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍),
%   left (B 절점), right (F 또는 R 절점), input (입력 신호 번호 또는 0), outputs (센서 출력 번호 목록, 아래쪽 포트를 왼쪽부터).
% 입력 신호 k: inputs(k, :) = [A b f φ] -> S(t) = A sin(2π f t + φ) + b.
% 입력은 Simulink Sine Wave와 Simulink-PS Converter (Filter input, second-order, 시정수 tau)로 넣는다.
% 변환기의 2차 필터는 1/(tau s + 1)^2이고 시작 상태는 입력의 정상 상태 (출력 S(0), 미분 0)다 (검수 에이전트 실험, 2026-12-14).
% 시작값은 모두 High 목표로 고정한다. 기록 시각 201개.

high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
model.name = name;
model.n_out = 201;
switch name
    case 'R1'
        R = 'Rotational/Elements/';
        P = 'Rotational/Sources/';
        N = 'Rotational/Sensors/';
        model.world = 'AB';
        model.unit = 'rad';
        model.t_end = 3;
        model.tau = 0.01;
        model.p = struct('k', 1, 'J', 0.01, 'b', 0.02);
        p = model.p;
        model.inputs = [0.2 0 1 0];
        model.blocks = {
            struct('lib', [N 'Torque Sensor (AB)'], 'params', {{}}, 'left', 0, 'right', 'a', 'input', 0, 'outputs', 3)
            struct('lib', [P 'Relative Angle Actuator (AB)'], 'params', {{}}, 'left', 'a', 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k)}, high('theta_rel', 0), high('theta_rel_unloaded', 0)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J)}, high('w', 0)]}, 'left', 2, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {{'damping', num2str(p.b)}}, 'left', 0, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', [1 2])
            };
        model.output_names = {'w2', 'theta2', 'torque'};
    case 'R2'
        R = 'Rotational/Elements/';
        P = 'Rotational/Sources/';
        N = 'Rotational/Sensors/';
        model.world = 'AB';
        model.unit = 'rad';
        model.t_end = 2;
        model.tau = 0.001;
        model.p = struct('b', 0.05, 'J', 0.01, 'k', 0.5);
        p = model.p;
        model.inputs = [0.1 0.05 2 0.3];
        model.blocks = {
            struct('lib', [P 'Relative Angle Actuator (AB)'], 'params', {{}}, 'left', 0, 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [R 'Rotational Damper (AB)'], 'params', {{'damping', num2str(p.b)}}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [R 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J)}, high('w', 0)]}, 'left', 2, 'right', 3, 'input', 0, 'outputs', [])
            struct('lib', [R 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k)}, high('theta_rel', 0), high('theta_rel_unloaded', 0)]}, 'left', 0, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Rotational Motion Sensor (AB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', 3)
            };
        model.output_names = {'w2', 'theta2', 'theta1'};
    case 'L1'
        E = 'Translational/Elements/';
        S = 'Translational/Sources/';
        N = 'Translational/Sensors/';
        U = 'Translational/Utilities/';
        model.world = 'PB';
        model.unit = 'm';
        model.t_end = 3;
        model.tau = 0.01;
        model.p = struct('k', 100, 'r', 0.1, 'm', 0.5, 'b', 1, 'g', 9.81, 'beta_deg', 30);
        p = model.p;
        model.inputs = [0.05 0.2 0.5 0];
        model.blocks = {
            struct('lib', [N 'Force Sensor (PB)'], 'params', {{}}, 'left', 0, 'right', 'a', 'input', 0, 'outputs', 3)
            struct('lib', [S 'Length Actuator (PB)'], 'params', {{}}, 'left', 'a', 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k)}, high('length', p.r), high('rest_length', p.r)]}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.m)}, high('v', 0)]}, 'left', 2, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b)}}, 'left', 0, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [U 'Mechanical Translational Properties (PB)'], 'params', {{'gravity', num2str(p.g), 'beta', num2str(p.beta_deg), 'beta_unit', 'deg'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', [1 2])
            };
        model.output_names = {'v2', 'x2', 'force'};
    case 'L2'
        E = 'Translational/Elements/';
        S = 'Translational/Sources/';
        N = 'Translational/Sensors/';
        model.world = 'PB';
        model.unit = 'm';
        model.t_end = 2;
        model.tau = 0.001;
        model.p = struct('b', 2, 'm', 0.2, 'k', 50, 'l', 0.05);
        p = model.p;
        model.inputs = [0.02 0 1.5 0.5];
        model.blocks = {
            struct('lib', [S 'Length Actuator (PB)'], 'params', {{}}, 'left', 0, 'right', 1, 'input', 1, 'outputs', [])
            struct('lib', [E 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b)}}, 'left', 1, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [E 'Mass (PB)'], 'params', {[{'mass', num2str(p.m)}, high('v', 0)]}, 'left', 2, 'right', [], 'input', 0, 'outputs', [])
            struct('lib', [E 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k)}, high('length', p.l), high('rest_length', 0)]}, 'left', 0, 'right', 2, 'input', 0, 'outputs', [])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute'}}, 'left', [], 'right', 2, 'input', 0, 'outputs', [1 2])
            struct('lib', [N 'Translational Motion Sensor (PB)'], 'params', {{'reference', 'foundation.enum.MeasurementReference.absolute', 'velocity_port', 'false'}}, 'left', [], 'right', 1, 'input', 0, 'outputs', 3)
            };
        model.output_names = {'v2', 'x2', 'x1'};
    otherwise
        error('unknown model %s', name);
end
end
