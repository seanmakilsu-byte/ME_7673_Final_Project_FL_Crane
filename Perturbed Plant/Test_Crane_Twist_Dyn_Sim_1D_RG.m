% Code that simulates PD and RG using RK4
clear;clc;close all;

% Paraameters
g = 9.81;                   % gravity [m/s^2]
l = 0.747570305;            % pivot to payload COM distance [m]
tau = 1;                    % trolley velocity servo time constant [s]
m = 742.86/1000;            % payload mass [kg]
Ix = 0.004951111;            % [kg*m^2]
Iy = 0.005909108;            % [kg*m^2]
Iz = (Ix + Iy)/2;
cp = 0.007440584;            % p swing damping
cq = 0.005670513;            % q swing damping
c_phi = 0.005;               % torsional damping [N*m*s/rad]
k_phi = 0.05;                % torsional spring stiffness [N*m/rad]

%pertibation
pert = 1.5;

% Initial Conditions
x0(1)  = 0;                 % xc [m]
x0(2)  = 0;                 % vx [m/s]
x0(3)  = 0;                 % yc [m]
x0(4)  = 0;                 % vy [m/s]
x0(5)  = deg2rad(0);        % p [rad]
x0(6)  = 0;                 % p_dot [rad/s]
x0(7)  = deg2rad(0);        % q [rad]
x0(8)  = 0;                 % q_dot [rad/s]
x0(9)  = deg2rad(0);        % phi [rad]
x0(10) = 0;                 % phi_dot [rad/s]

% time vector
dt = 1/50;
t_vec = 0:dt:60;
N = length(t_vec);

% one-second prediction horizon
Pre_Horz = 2*round(1/dt);

% desired position
x_ref = 0.7*ones(1,N);
y_ref = 0.7*ones(1,N);

%gains
kp = 1.0;
kd = 0.8;
% kp = 0.02;
% kd = 0.2;
velocity_limit = 1.0;

Limits = [   1;       0;      1;     0;    1;     -1;    1;     -1;    deg2rad(2); deg2rad(2); ];
          % x_max   x_min   y_max  y_min  vx_max vx_min vy_max vy_min     p_max     q_max    

X = zeros(10,N);
X(:,1) = x0;
vx_cmd_plot = zeros(N,1);
vy_cmd_plot = zeros(N,1);
x_ref_mod = zeros(1,N);
y_ref_mod = zeros(1,N);
beta_vec = zeros(1,N);

% finding payload position
[payload_x0, payload_y0] = payloadPositionRigid(x0,l);
rk_prev_x_RG = payload_x0;
rk_prev_y_RG = payload_y0;
x_ref_mod(1) = rk_prev_x_RG;
y_ref_mod(1) = rk_prev_y_RG;

% Closed-Loop RK4 Simulation with Reference Governor
for k = 1:N-1

    xk = X(:,k);
    % Chooseing largest feasible beta
    beta = choose_beta_fct_RigidPayload(x_ref(k), y_ref(k),xk, Limits, kp, kd, velocity_limit, ...
        rk_prev_x_RG, rk_prev_y_RG, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi,dt, Pre_Horz);
    beta_vec(k) = beta;

    % Modify the desired reference
    x_ref_mod(k) = rk_prev_x_RG + beta*(x_ref(k) - rk_prev_x_RG);

    y_ref_mod(k) = rk_prev_y_RG + beta*(y_ref(k) - rk_prev_y_RG);

    % closed-loop RK4 Integration
    % RK4 stage 1
    [vx_cmd1, vy_cmd1] = payloadPDController(xk, x_ref_mod(k), y_ref_mod(k), kp, kd, velocity_limit, l);
    vx_cmd_plot(k) = vx_cmd1;
    vy_cmd_plot(k) = vy_cmd1;

    k1 = craneDynamics2D_RigidPayload(xk, vx_cmd1, vy_cmd1, g, l, tau,m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, pert);

    % RK4 stage 2
    x2 = xk + 0.5*dt*k1;

    [vx_cmd2, vy_cmd2] = payloadPDController(x2, x_ref_mod(k), y_ref_mod(k), kp, kd, velocity_limit, l);

    k2 = craneDynamics2D_RigidPayload(x2, vx_cmd2, vy_cmd2, g, l, tau,m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, pert);

    % RK4 stage 3
    x3 = xk + 0.5*dt*k2;

    [vx_cmd3, vy_cmd3] = payloadPDController(x3, x_ref_mod(k), y_ref_mod(k), kp, kd, velocity_limit, l);
    k3 = craneDynamics2D_RigidPayload(x3, vx_cmd3, vy_cmd3, g, l, tau,m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, pert);

    % RK4 stage 4
    x4 = xk + dt*k3;

    [vx_cmd4, vy_cmd4] = payloadPDController(x4, x_ref_mod(k), y_ref_mod(k), kp, kd, velocity_limit, l);

    k4 = craneDynamics2D_RigidPayload(x4, vx_cmd4, vy_cmd4, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, pert);

    % Advance state
    X(:,k+1) = xk + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);

    % RG move begins from the reference accepted this step.
    rk_prev_x_RG = x_ref_mod(k);
    rk_prev_y_RG = y_ref_mod(k);
end

% Fill Last Samples

x_ref_mod(N) = x_ref_mod(N-1);
y_ref_mod(N) = y_ref_mod(N-1);
beta_vec(N) = beta_vec(N-1);
[vx_cmd_plot(N), vy_cmd_plot(N)] = payloadPDController(X(:,N), x_ref_mod(N), y_ref_mod(N), kp, kd, velocity_limit, l);

% Convert storage to the same orientation as the original ode45 output.
X = X.';
t = t_vec.';

% Extract States

xc      = X(:,1);
vx      = X(:,2);
yc      = X(:,3);
vy      = X(:,4);
p       = X(:,5);
p_dot   = X(:,6);
q       = X(:,7);
q_dot   = X(:,8);
phi     = X(:,9);
phi_dot = X(:,10);

% Payload Position History

payload_x = X(:,1) - l*sin(X(:,7)).*cos(X(:,5));
payload_y = X(:,3) - l*sin(X(:,5));

% CSV 1: Commanded Velocities

% command_velocity_data = table([t; t(end)+dt], [X(:,2)*1000; 0], [X(:,4)*1000; 0], ...
%     'VariableNames', {'time_sec', 'vx_cmd_mmps', 'vy_cmd_mmps'});
% 
% writetable(command_velocity_data, 'Cmd_Vel_PtoP_RG.csv');

% CSV 2: All States + RG Signals

simulation_data = table(t, X(:,1), X(:,2), X(:,3), X(:,4), X(:,5), X(:,6), X(:,7), ...
    X(:,8), X(:,9), X(:,10), payload_x, payload_y, vx_cmd_plot, vy_cmd_plot, x_ref.', y_ref.', ...
    x_ref_mod.', y_ref_mod.', beta_vec.', Limits(9)*ones(length(t),1), Limits(10)*ones(length(t),1),...
    'VariableNames', { 'time_sec', 'x_m', 'x_dot_mps', 'y_m', 'y_dot_mps', 'p_rad', 'p_dot_radps', 'q_rad', ...
    'q_dot_radps', 'phi_rad', 'phi_dot_radps', 'payload_x_m', 'payload_y_m', 'vx_cmd_mps', 'vy_cmd_mps', ...
    'x_ref_m', 'y_ref_m', 'x_ref_mod_m', 'y_ref_mod_m', 'beta' 'p_angle_Limit_rad', 'q_angle_Limit_rad'});

writetable(simulation_data, 'Rigid_Payload_Sim_PtoP_RG.csv');

% Plot Swing Angles
figure;
plot(t,rad2deg(p),'LineWidth',1.5); hold on;grid on;
plot(t,rad2deg(q),'LineWidth',1.5);
plot(t, rad2deg(Limits(9))*ones(size(t)), 'r--','LineWidth',1.2);
plot(t,-rad2deg(Limits(9))*ones(size(t)), 'r--','LineWidth',1.2);
plot(t, rad2deg(Limits(10))*ones(size(t)), 'k--','LineWidth',1.2);
plot(t,-rad2deg(Limits(10))*ones(size(t)), 'k--','LineWidth',1.2);
xlabel('Time (s)');ylabel('Swing Angle (deg)');
legend('p','q','p limits','','q limits','','Location','best');
title('Payload Swing with Reference Governor');

% Plot Payload Twist
figure;
plot(t,rad2deg(phi),'LineWidth',1.5);grid on;
xlabel('Time (s)');ylabel('\phi (deg)');
title('Payload Twist');

% Plot Trolley Position and Governed Reference
figure;
plot(t,xc,'LineWidth',1.5); hold on;grid on;
plot(t,x_ref,'k--','LineWidth',1.2);
plot(t,x_ref_mod,'m--','LineWidth',1.5);
plot(t,Limits(1)*ones(size(t)),'r--','LineWidth',1.0);
plot(t,Limits(2)*ones(size(t)),'r--','LineWidth',1.0);
xlabel('Time (s)');ylabel('X Position (m)');
legend('x_c','Original X Reference','Governed X Reference','X Limits','','Location','best');
title('X Position Reference Governor');

figure;
plot(t,yc,'LineWidth',1.5); hold on;grid on;
plot(t,y_ref,'k--','LineWidth',1.2);
plot(t,y_ref_mod,'m--','LineWidth',1.5);
plot(t,Limits(3)*ones(size(t)),'r--','LineWidth',1.0);
plot(t,Limits(4)*ones(size(t)),'r--','LineWidth',1.0);
xlabel('Time (s)');ylabel('Y Position (m)');
legend('y_c','Original Y Reference','Governed Y Reference','Y Limits','','Location','best');
title('Y Position Reference Governor');

% Plot Payload Position
figure;
plot(t,payload_x,'LineWidth',1.5); hold on;grid on;
plot(t,x_ref,'k--','LineWidth',1.2);
plot(t,x_ref_mod,'m--','LineWidth',1.5);
xlabel('Time (s)');ylabel('Payload X Position (m)');
legend('Payload X','Original X Reference','Governed X Reference','Location','best');
title('Payload X Tracking');

figure;
plot(t,payload_y,'LineWidth',1.5); hold on;grid on;
plot(t,y_ref,'k--','LineWidth',1.2);
plot(t,y_ref_mod,'m--','LineWidth',1.5);
xlabel('Time (s)');ylabel('Payload Y Position (m)');
legend('Payload Y','Original Y Reference','Governed Y Reference','Location','best');
title('Payload Y Tracking');

% Plot Trolley Velocity
figure;
plot(t,vx,'LineWidth',1.5); hold on;grid on;
plot(t,vy,'LineWidth',1.5);
plot(t,vx_cmd_plot,'--','LineWidth',1.5);
plot(t,vy_cmd_plot,'--','LineWidth',1.5);
xlabel('Time (s)');ylabel('Trolley Velocity (m/s)');
legend('v_x','v_y','v_{x,cmd}','v_{y,cmd}','Location','best');
title('Trolley Velocity');

figure;
plot(t,vx,'b','LineWidth',1.5); hold on;grid on;
plot(t,vy,'r--','LineWidth',1.5);
xlabel('Time (s)');ylabel('Trolley Velocity (m/s)');
legend('v_x','v_y','Location','best');
title('Trolley Velocity');

% Plot Beta
figure;
plot(t,beta_vec,'LineWidth',1.5);grid on;
xlabel('Time (s)');ylabel('\beta');
title('Reference Governor Beta');ylim([-0.05 1.05]);

% Plot Original and Governed 2-D References
figure;
plot(x_ref,y_ref,'k--','LineWidth',1.5); hold on; grid on;
plot(x_ref_mod,y_ref_mod,'m--','LineWidth',1.5);
plot(xc,yc,'b','LineWidth',1.5);
plot(payload_x,payload_y,'r','LineWidth',1.5);
axis equal;xlabel('X Position (m)');ylabel('Y Position (m)');
legend('Original Reference','Governed Reference','Trolley','Payload','Location','best');
title('2-D Reference Governor Path');

% Payload and Cart X and Y Positions vs Time
figure;
plot(t,payload_x,'b','LineWidth',1.5); hold on; grid on;
plot(t,payload_y,'r','LineWidth',1.5);
plot(t,xc,'b--','LineWidth',1.5);
plot(t,yc,'r--','LineWidth',1.5);
plot(t,x_ref,'k:','LineWidth',1.5);
plot(t,y_ref,'k:','LineWidth',1.5, 'HandleVisibility','off');
xlabel('Time (s)');ylabel('Position (m)');
title('Payload and Cart Position Tracking');

legend('Payload X','Payload Y','Cart X','Cart Y','Desired Position','Location','best');

% Payload Tracking Error vs Time
error_x = x_ref(:) - payload_x;
error_y = y_ref(:) - payload_y;

figure;
plot(t,error_x,'b','LineWidth',1.5); hold on; grid on;
plot(t,error_y,'r--','LineWidth',1.5);
yline(0,'k--','HandleVisibility','off');
xlabel('Time (s)'); ylabel('Tracking Error (m)');
title('Payload Position Tracking Error');
legend('e_x','e_y','Location','best');


% Theta X and Theta Y vs Time
theta_x = p;
theta_y = q;
figure;
plot(t,rad2deg(theta_x),'b','LineWidth',1.5); hold on;grid on;
plot(t,rad2deg(theta_y),'r--','LineWidth',1.5);
yline(rad2deg(Limits(9)),'k--','LineWidth',1.2);
yline(-rad2deg(Limits(9)),'k--','LineWidth',1.2);
xlabel('Time (s)');ylabel('Swing Angle (deg)');
title('Payload Swing Angles');
legend('\theta_x','\theta_y','Swing Limit','Location','best');

% Payload PD Controller

function [vx_cmd, vy_cmd] = payloadPDController(x, x_ref, y_ref, kp, kd, velocity_limit, l)

    % Payload position from the rigid-payload geometry.
    payload_x = x(1) - l*sin(x(7))*cos(x(5));
    payload_y = x(3) - l*sin(x(5));

    error_x = x_ref - payload_x;
    error_y = y_ref - payload_y;

    % Preserve the working controller structure from the original file.
    vx_cmd = kp*error_x - kd*x(8);   % q_dot feedback
    vy_cmd = kp*error_y - kd*x(6);   % p_dot feedback

    % Velocity saturation.
    vx_cmd = min(max(vx_cmd,-velocity_limit),velocity_limit);
    vy_cmd = min(max(vy_cmd,-velocity_limit),velocity_limit);
end

% Payload Position Helper

function [payload_x, payload_y] = payloadPositionRigid(x,l)

    payload_x = x(1) - l*sin(x(7))*cos(x(5));
    payload_y = x(3) - l*sin(x(5));
end

% Reference Governor: Choose Beta

function beta = choose_beta_fct_RigidPayload(rk_x_rg, rk_y_rg, x_current, Limits, kp, kd, velocity_limit, ...
    rk_prev_x_rg, rk_prev_y_rg, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, dt, Pre_Horz)

    % First try the full requested reference move.
    beta_test = 1.0;

    if referenceMoveIsFeasible(beta_test, rk_x_rg, rk_y_rg, x_current, Limits, kp, kd, velocity_limit, ...
            rk_prev_x_rg, rk_prev_y_rg, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, dt, Pre_Horz)
        beta = 1.0;
        return;
    end

    % If beta = 1 is not feasible, use bisection
    beta_lo = 0.0;
    beta_hi = 1.0;
    beta_trials = 10;

    for trial = 1:beta_trials

        beta_test = 0.5*(beta_lo + beta_hi);

        feasible = referenceMoveIsFeasible(beta_test, rk_x_rg, rk_y_rg, x_current, Limits, kp, kd, ...
            velocity_limit, rk_prev_x_rg, rk_prev_y_rg, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, dt, Pre_Horz);

        if feasible
            beta_lo = beta_test;
        else
            beta_hi = beta_test;
        end
    end

    beta = beta_lo;
end

% Reference Governor Feasibility Prediction
function feasible = referenceMoveIsFeasible(beta_test, rk_x_rg, rk_y_rg, x_current, Limits, kp, kd, velocity_limit, ...
    rk_prev_x_rg, rk_prev_y_rg, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, dt, Pre_Horz)

    ref_x_mod = rk_prev_x_rg + beta_test*(rk_x_rg - rk_prev_x_rg);

    ref_y_mod = rk_prev_y_rg + beta_test*(rk_y_rg - rk_prev_y_rg);

    x_test = x_current;
    feasible = true;

    for i = 1:Pre_Horz

        % Predict one step with the same closed-loop RK4 method
        % RK4 stage 1
        [vx_cmd1, vy_cmd1] = payloadPDController(x_test, ref_x_mod, ref_y_mod, kp, kd, velocity_limit, l);

        k1 = craneDynamics2D_RigidPayload(x_test, vx_cmd1, vy_cmd1, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, 1.0);

        % RK4 stage 2
        x2 = x_test + 0.5*dt*k1;

        [vx_cmd2, vy_cmd2] = payloadPDController(x2, ref_x_mod, ref_y_mod, kp, kd, velocity_limit, l);

        k2 = craneDynamics2D_RigidPayload( x2, vx_cmd2, vy_cmd2,  g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, 1.0);

        % RK4 stage 3
        x3 = x_test + 0.5*dt*k2;

        [vx_cmd3, vy_cmd3] = payloadPDController(  x3, ref_x_mod, ref_y_mod, kp, kd, velocity_limit, l);

        k3 = craneDynamics2D_RigidPayload( x3, vx_cmd3, vy_cmd3, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, 1.0);

        % RK4 stage 4
        x4 = x_test + dt*k3;

        [vx_cmd4, vy_cmd4] = payloadPDController(x4, ref_x_mod, ref_y_mod, kp, kd, velocity_limit, l);

        k4 = craneDynamics2D_RigidPayload(x4, vx_cmd4, vy_cmd4, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi, 1.0);

        x_test = x_test + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);

        % Constraint check
        if x_test(1) > Limits(1) || x_test(1) < Limits(2) || ...
           x_test(3) > Limits(3) || x_test(3) < Limits(4) || ...
           x_test(2) > Limits(5) || x_test(2) < Limits(6) || ...
           x_test(4) > Limits(7) || x_test(4) < Limits(8) || ...
           abs(x_test(5)) > Limits(9) || abs(x_test(7)) > Limits(10)

            feasible = false;
            return;
        end
    end
end


function x_dot = craneDynamics2D_RigidPayload(x, vx_cmd, vy_cmd, g, l, tau, m, Ix, Iy, Iz, cp, cq, c_phi, k_phi,pert)

xc      = x(1);
vx      = x(2);
yc      = x(3);
vy      = x(4);
p       = x(5);
p_dot   = x(6);
q       = x(7);
q_dot   = x(8);
phi     = x(9);
phi_dot = x(10);

vx_dot = (vx_cmd - vx)/tau;
vy_dot = (vy_cmd - vy)/tau;

% Mass Matrix
M = rigidPayloadMassMatrix(p, q, phi, l, m, Ix, Iy, Iz);
M_pert = pert*M;

% Coriolis / Centrifugal Terms
Cqd = rigidPayloadCoriolis( p, q, phi, p_dot, q_dot, phi_dot, l, m, Ix, Iy, Iz);
Cqd_pert = pert*Cqd;
sp = sin(p);
cp_angle = cos(p);
sq = sin(q);
cq_angle = cos(q);

Jv = [l*sq*sp,        -l*cq_angle*cp_angle,    0;
     -l*cp_angle,      0,                      0;
      l*cq_angle*sp,   l*sq*cp_angle,          0];

% Trolley Acceleration
a_trolley = [ ...
    vx_dot;
    vy_dot;
    0];

% Generalized Force Due to Trolley Acceleration
Qtrolley = -m * Jv.' * a_trolley;

% Gravity
Qg = [-m*g*l*sp*cq_angle;
     -m*g*l*cp_angle*sq;
     0];

% Rope Torsional Spring
Qspring = [0;
           0;
      -k_phi*phi];

% Damping
Qdamp = [-cp*p_dot;
         -cq*q_dot;
       -c_phi*phi_dot];

% Total Generalized Force
Q = Qtrolley + Qg + Qspring + Qdamp;

eta_ddot = M_pert \ (Q - Cqd_pert);
p_ddot = eta_ddot(1);
q_ddot = eta_ddot(2);
phi_ddot = eta_ddot(3);

% State Derivatives
x_dot = zeros(10,1);

x_dot(1) = vx;
x_dot(2) = vx_dot;
x_dot(3) = vy;
x_dot(4) = vy_dot;
x_dot(5) = p_dot;
x_dot(6) = p_ddot;
x_dot(7) = q_dot;
x_dot(8) = q_ddot;
x_dot(9)  = phi_dot;
x_dot(10) = phi_ddot;


end
