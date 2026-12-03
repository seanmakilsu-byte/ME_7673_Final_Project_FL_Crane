% Code to help derive the math for the 
% input-output feedback linearization controller
clear;clc;close all;
syms l theta_x theta_y theta_z vx vy dot_theta_x dot_theta_y p q phi dp dq dphi

J = [l*sin(theta_y)*sin(theta_x) -l*cos(theta_y)*cos(theta_x) 0;
          -l*cos(theta_x)              0                      0];

J_dthx = diff(J, theta_x)

J_dthy = diff(J, theta_y)

dot_J = J_dthx*dot_theta_x + J_dthy*dot_theta_y

dot_J = subs(dot_J,theta_x,p)
dot_J = subs(dot_J,theta_y,q)
dot_J = subs(dot_J,theta_z,phi)
dot_J = subs(dot_J,dot_theta_x,dp)
dot_J = subs(dot_J,dot_theta_y,dq)
% dot_J = subs(dot_J,dot_theta_z,dphi)