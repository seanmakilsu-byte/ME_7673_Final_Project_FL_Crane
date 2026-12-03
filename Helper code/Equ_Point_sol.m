% Finding Equilibrium points for crane system

clear;clc;close all;
% xc = x(1); yc = x(3);
% vx = x(2); vy = x(4);
% p = x(5); dp = x(6); 
% q = x(7); dq = x(8);
% phi = x(9); dphi = x(10);

syms xc yc vx vy p q dp dq phi dphi m l Ix Iy Iz cp cq cphi kphi

% m = 742.86/1000;
% l = 0.747570305;
% Ix = 0.004951111;
% Iy = 0.005909108;
% Iz = (Ix+Iy)/2;
% cp = 0.007440584;
% cq = 0.005670513;
% cphi = 0.005;
% kphi = 0.05;

g = 9.81;
tau = 1;
% Mass Matrix
M11 = m*l^2 + Ix*(cos(phi))^2 + Iy*(sin(phi))^2;
M12 = (Ix - Iy)*cos(p)*sin(phi)*cos(phi);
M13 = 0;
M21 = M12;
M22 = m*l^2*(cos(p))^2 + Iz*(sin(p))^2 + Ix*(cos(p))^2*(sin(phi))^2 + ...
      Iy*(cos(p))^2*(cos(phi))^2;
M23 = Iz*sin(p);
M31 = 0;
M32 = M23;
M33 = Iz;

M = [M11, M12, M13;
     M21, M22, M23;
     M31, M32, M33];

% Coriolis Matrix

dM11dphi = (Iy - Ix)*sin(2*phi);
dM12dp = -(Ix - Iy)*sin(p)*sin(phi)*cos(phi);
dM12dphi = (Ix - Iy)*cos(p)*cos(2*phi);
dM22dp = 2*sin(p)*cos(p)*(Iz - m*l^2 - Ix*(sin(phi))^2 - ...
       Iy*(cos(phi))^2);
dM22dphi = (Ix - Iy)*(cos(p))^2*sin(2*phi);
dM23dp = Iz*cos(p);

C11 = (1/2)*dM11dphi*dphi;
C12 = -(1/2)*dM22dp*dq + (1/2)*(dM12dphi - dM23dp)*dphi;
C13 = (1/2)*dM11dphi*dp + (1/2)*(dM12dphi - dM23dp)*dq;
C21 = dM12dp*dp + (1/2)*dM22dp*dq + (1/2)*(dM12dphi + dM23dp)*dphi;
C22 = (1/2)*dM22dp*dp + (1/2)*dM22dphi*dphi;
C23 = (1/2)*(dM12dphi + dM23dp)*dp + (1/2)*dM22dphi*dq;
C31 = -(1/2)*dM11dphi*dp + (1/2)*(dM23dp - dM12dphi)*dq;
C32 = (1/2)*(dM23dp - dM12dphi)*dp - (1/2)*dM22dphi*dq;
C33 = 0;

C = [C11, C12, C13;
     C21, C22, C23;
     C31, C32, C33];

% Damping
F_damp = [-cp*dp; -cq*dq; -cphi*dphi];

% Gravity
G = [m*g*l*sin(p)*cos(q); m*g*l*cos(p)*sin(q); 0];

% Torsion
T = [0; 0; kphi*phi];

% Trolley Forces
vx_cmd = 0;
vy_cmd = 0;
ddx = (vx_cmd - vx)/tau;
ddy = (vy_cmd - vy)/tau;
F_trolley = [-m*l*sin(q)*sin(p)*ddx + m*l*cos(p)*ddy;
             m*l*cos(q)*cos(p)*ddx;
             0];

% Forces together
F = F_damp - G - T + F_trolley;

% Accelerations
dn = [dp; dq; dphi];
% M cannot be 0
equal0 = F - C*dn;

% x_sim(1) = vx; x_sim(2) = ddx;
% x_sim(3) = vy; x_sim(4) = ddy;
% x_sim(5) = dp; x_sim(6) = ddn(1);
% x_sim(7) = dq; x_sim(8) = ddn(2);
% x_sim(9) = dphi; x_sim(10) = ddn(3);

equal0 = simplify(subs(equal0,[vx vy dp dq dphi],[ 0 0 0 0 0]))
ddn = M\(equal0);

equ_point = solve(equal0 == 0,[p,q,phi]);
equ_points = [equ_point.p, equ_point.q, equ_point.phi]


dx = [vx; ddx; vy; ddy; dp; ddn(1); dq; ddn(2); dphi; ddn(3)];



