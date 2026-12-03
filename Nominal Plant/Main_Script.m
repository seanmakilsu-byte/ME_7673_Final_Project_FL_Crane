% Sean Maki   Date 12/4/2026
% Code to simulate dynamics for the nonlinear pendulum
% ME 7673 final Project
clear;clc;close all;
%% Parameters

m = 742.86/1000;
l = 0.747570305;
Ix = 0.004951111;
Iy = 0.005909108;
Iz = (Ix+Iy)/2;
cp = 0.007440584;
cq = 0.005670513;
cphi = 0.005;
kphi = 0.05;

%% Inital Conditions

x0 =  [ 0   0   0   0   deg2rad(0)  0   deg2rad(0)  0   deg2rad(0)    0];
%x0 = [ xc  vx  yc  vy      p       dp       q      dq     phi       dphi]

t = 0:(1/50):60;
[t_sim, x_sim] = ode45( @(t,x) pend_dyn_FL(t,x,m,l,Ix,Iy,Iz,cp,cq,cphi,kphi),t,x0);

vx_cmd_sim = zeros(length(t_sim),1);
vy_cmd_sim = zeros(length(t_sim),1);

for i = 1:length(t_sim)

    [~,vx_cmd_sim(i),vy_cmd_sim(i)] = pend_dyn_FL(t_sim(i),x_sim(i,:)',m,l,Ix,Iy,Iz,cp,cq,cphi,kphi);

end

figure
plot(t_sim,rad2deg(x_sim(:,5)),'b'); grid on; hold on;
plot(t_sim,rad2deg(x_sim(:,7)),'r--');
%plot(t_sim,rad2deg(x_sim(:,9)));
xlabel("time (s)");ylabel("angle (deg)")
legend('\theta_x','\theta_y'); title ("Angles \theta_x, \theta_y vs time")
%legend('p','q','\phi'); title ("Angles p, q, \phi vs time")

figure
plot(t_sim,vx_cmd_sim,'b'); grid on; hold on;
plot(t_sim,vy_cmd_sim,'r--');
xlabel("time (s)");ylabel("Commanded Velocity [m/s]")
legend('V_x','V_y'); title ("Commanded velocity vs time")

%% Payload Position

payload_x = x_sim(:,1) - l*sin(x_sim(:,7)).*cos(x_sim(:,5));
payload_y = x_sim(:,3) - l*sin(x_sim(:,5));

%% Payload Tracking Error

xd = 0.7;
yd = 0.7;

% Calculate tracking errors
e_x = payload_x - xd;
e_y = payload_y - yd;

e_RMS = sqrt(trapz(t_sim, e_x.^2 + e_y.^2)/60)

% Plot tracking error
figure
plot(t_sim,e_x,'b','LineWidth',1.5); grid on; hold on;
plot(t_sim,e_y,'r--','LineWidth',1.5);
yline(0,'k--','LineWidth',1.5);

xlabel("Time (s)");
ylabel("Tracking Error (m)");
legend('e_x','e_y','Zero Error','Location','best');
title("Payload Tracking Error vs Time");

figure
plot(t_sim,payload_x,'b','LineWidth',1.5); grid on; hold on;
plot(t_sim,payload_y,'r','LineWidth',1.5);
plot(t_sim,x_sim(:,1),'b--','LineWidth',1.5); grid on; hold on;
plot(t_sim,x_sim(:,3),'r--','LineWidth',1.5);
yline(0.7,'k--','LineWidth',1.5);

xlabel("Time (s)");
ylabel("Position (m)");
legend('Payload Payload X','Payload Payload Y','Cart Payload X',...
'Cart Payload Y','Desired Position','Location','best');
title("Position vs Time");

figure
plot(t_sim,x_sim(:,1),'LineWidth',1.5); grid on; hold on;
plot(t_sim,x_sim(:,3),'LineWidth',1.5);
yline(0.7,'k--','LineWidth',1.5);
xlabel("Time (s)");
ylabel("Cart Position (m)");
legend('Cart X','Cart Y','Desired Position','Location','best');
title("Cart Position vs Time");

% Plotting both results on one figure
% Reading csv from PDRG sim
paper_sim_results = readtable("Rigid_Payload_Sim_PtoP_RG.csv");
t_paper = paper_sim_results{:,1};
p_paper = rad2deg(paper_sim_results{:,6});
q_paper = rad2deg(paper_sim_results{:,8});
phi_paper = rad2deg(paper_sim_results{:,10});
x_RG = paper_sim_results{:,2};
y_RG = paper_sim_results{:,4};
vx_RG = paper_sim_results{:,3};
vy_RG = paper_sim_results{:,5};
x_ref_RG = paper_sim_results{:,16};
y_ref_RG = paper_sim_results{:,17};

payload_x_RG = x_RG - l*sin(deg2rad(q_paper)).*cos(deg2rad(p_paper));
payload_y_RG = y_RG - l*sin(deg2rad(p_paper));

ex_RG = payload_x_RG - x_ref_RG;
ey_RG = payload_y_RG - y_ref_RG;

e_RMS_RG = sqrt(trapz(t_paper, ex_RG.^2 + ey_RG.^2)/60)

% tracking error
figure
plot(t_sim,e_x,'b','LineWidth',2); grid on; hold on;
plot(t_sim,e_y,'r--','LineWidth',2);
plot(t_paper,ex_RG,'c','LineWidth',2);
plot(t_paper,ey_RG,'m--','LineWidth',2);
xlabel("Time (s)"); ylabel("error (m)");
title('Error for FL and RG Vs Time - Nominal')
legend('e_x - FL','e_y - FL','e_x - RG','e_y - RG','Location','best')

% Plotting Position
figure
plot(t_sim,payload_x,'b','LineWidth',2); grid on; hold on;
plot(t_sim,payload_y,'r--','LineWidth',2);
plot(t_paper,payload_x_RG,'c','LineWidth',2);
plot(t_paper,payload_y_RG,'m--','LineWidth',2);
xlabel("Time (s)"); ylabel("Position (m)");
title('Payload Position for FL and RG Vs Time - Nominal')
legend('Payload Position x - FL','Payload Position y - FL','Payload Position x - RG',...
    'Payload Position y - RG','Location','best')

% Ploting angles

figure
plot(t_sim,rad2deg(x_sim(:,5)),'b','LineWidth',2); grid on; hold on;
plot(t_sim,rad2deg(x_sim(:,7)),'r--','LineWidth',2);
plot(t_paper,p_paper,'c','LineWidth',2);
plot(t_paper,q_paper,'m--','LineWidth',2);
xlabel("Time (s)"); ylabel("Angle (deg)");
title('Swing angle for FL and RG Vs Time - Nominal')
legend('\theta_x - FL','\theta_y - FL','\theta_x - RG','\theta_y - RG','Location','best')

% Commanded velocities

figure
plot(t_sim,vx_cmd_sim,'b'); grid on; hold on;
plot(t_sim,vy_cmd_sim,'r--');
plot(t_paper,vx_RG,'c','LineWidth',2);
plot(t_paper,vy_RG,'m--','LineWidth',2);
xlabel("time (s)");ylabel("Commanded Velocity [m/s]")
legend('V_(_x_,_c_m_d_) - FL','V_(_y_,_c_m_d_) - FL','V_(_x_,_c_m_d_) - RG','V_(_y_,_c_m_d_) - RG','Location','best'); 
title ("Commanded velocity for FL and RG vs time - Nominal")

inx_f = 200;
figure
plot(t_sim(1:inx_f),vx_cmd_sim(1:inx_f),'b'); grid on; hold on;
plot(t_sim(1:inx_f),vy_cmd_sim(1:inx_f),'r--');
plot(t_paper(1:inx_f),vx_RG(1:inx_f),'c','LineWidth',2);
plot(t_paper(1:inx_f),vy_RG(1:inx_f),'m--','LineWidth',2);
xlabel("time (s)");ylabel("Commanded Velocity [m/s]")
legend('V_(_x_,_c_m_d_) - FL','V_(_y_,_c_m_d_) - FL','V_(_x_,_c_m_d_) - RG','V_(_y_,_c_m_d_) - RG','Location','best'); 
title ("Commanded velocity for FL and RG vs time - Nominal")

%% Plotting dynamics to test plant dyn are the same

% figure
% plot(t_sim,rad2deg(x_sim(:,5))); grid on; hold on;
% plot(t_sim,rad2deg(x_sim(:,7)));
% plot(t_sim,rad2deg(x_sim(:,9)));
% xlabel("time (s)");ylabel("angle (deg)")
% legend('p','q','\phi'); title ("Angles p, q, \phi vs time")
% 
% % PD RG Dynamics
% paper_sim_results = readtable("Rigid_Payload_Sim_PtoP_PD.csv");
% t_paper = paper_sim_results{:,1};
% p_paper = rad2deg(paper_sim_results{:,6});
% q_paper = rad2deg(paper_sim_results{:,8});
% phi_paper = rad2deg(paper_sim_results{:,10});
% 
% figure
% plot(t_sim,rad2deg(x_sim(:,5))); grid on; hold on;
% plot(t_sim,rad2deg(x_sim(:,7)));
% plot(t_sim,rad2deg(x_sim(:,9)));
% plot(t_paper,p_paper,'--');
% plot(t_paper,q_paper,'--');
% plot(t_paper,phi_paper,'--');
% xlabel("time (s)");ylabel("angle (deg)")
% legend('p','q','\phi','p_P_a_p_e_r','q_P_a_p_e_r','\phi_P_a_p_e_r'); title ("Angles p, q, \phi vs time")