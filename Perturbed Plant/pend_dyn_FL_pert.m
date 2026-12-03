function [dx,vx_cmd,vy_cmd] = pend_dyn_FL_pert(t,x,m,l,Ix,Iy,Iz,cp,cq,cphi,kphi)
    
    xc = x(1); yc = x(3);
    vx = x(2); vy = x(4);
    p = x(5); dp = x(6); 
    q = x(7); dq = x(8);
    phi = x(9); dphi = x(10);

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

    M_pert = 1.50*[M11, M12, M13;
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

    C_pert = 1.5*[C11, C12, C13;
         C21, C22, C23;
         C31, C32, C33];

    % Damping
    F_damp = [-cp*dp; -cq*dq; -cphi*dphi];
    F_damp_pert= 1*[-cp*dp; -cq*dq; -cphi*dphi];

    % Gravity
    G = [m*g*l*sin(p)*cos(q); m*g*l*cos(p)*sin(q); 0];

    G_pert = 1*[m*g*l*sin(p)*cos(q); m*g*l*cos(p)*sin(q); 0];
    
    % Torsion
    T = [0; 0; kphi*phi];
    T_pert = 1*[0; 0; kphi*phi];

    B = m*l*[-sin(q)*sin(p) cos(p);
             cos(q)*cos(p)    0
                  0            0];

    B_pert = 1*m*l*[-sin(q)*sin(p) cos(p);
             cos(q)*cos(p)    0
                  0            0];

    D = diag([cp,cq,cphi]);
    D_pert = 1*diag([cp,cq,cphi]);

    % Feedback Linearization Controller
    
    % Reference position
    y_d = [0.7; 0.7];
    dy_d = [0; 0];
    ddy_d = [0; 0];

    
    % gains
    K_p = 0.02*eye(2);
    K_d = 0.2*eye(2);

    %Cart velocity
    v = [vx;vy];
    
    % Pendulum angles
    dn = [dp; dq; dphi];

    % payload position

    y = [xc - l*sin(q)*cos(p); yc - l*sin(p)];
    
    J = [l*sin(q)*sin(p) -l*cos(q)*cos(p) 0;
          -l*cos(p)              0        0];

    dot_J = [dp*l*cos(p)*sin(q) + dq*l*cos(q)*sin(p), dp*l*cos(q)*sin(p) + dq*l*cos(p)*sin(q), 0;
                            dp*l*sin(p),                                       0, 0];
    % Payload Velocity
    dy = v + J*dn;

    e = y-y_d;
    de = dy - dy_d;
    %dde = -Kd*de - Kp*e;

    Psi = (eye(2) + J*(M\B));
    A = dot_J*dn - J*(M\C)*dn - J*(M\D)*dn - J*(M\G) - J*(M\T);

    u = tau*(Psi\(-K_d*de - K_p*e + (1/tau)*Psi*v - A));

    vx_cmd = u(1);
    vy_cmd = u(2);

    vx_cmd = min(max(vx_cmd,-1),1);
    vy_cmd = min(max(vy_cmd,-1),1);

    ddx = (1/tau)*(vx_cmd-vx);
    ddy = (1/tau)*(vy_cmd-vy);

    %Trolly force
    F_trolley = B*[ddx; ddy];
    F_trolley_pert = B_pert*[ddx; ddy];
    F = F_damp - G - T + F_trolley;
    F_pert = F_damp_pert - G_pert - T_pert + F_trolley_pert;
    ddn = M_pert\(F_pert - C_pert*dn);

    % State derivatives
    dx = [vx;
          ddx;
          vy;
          ddy;
          dp;
          ddn(1);
          dq;
          ddn(2);
          dphi;
          ddn(3)];

end