clear;clc;close all

syms ax ay az mx my mz q_bf

a = [ax; ay; az];
eb_z = -a./norm(a);
m = [mx;my;mz];
eb_y = cross(eb_z,m)./norm(cross(eb_z,m));
eb_x = cross(eb_y,eb_z)./norm(cross(eb_y,eb_z));
R_bf = [eb_x eb_y eb_z]';
mu = acos((trace(R_bf) - 1)/2);
e = (1/2*sin(mu)) * [R_bf(2,3) - R_bf(3,2);
                     R_bf(3,1) - R_bf(1,3);
                     R_bf(1,2) - R_bf(2,1)];
q0 = 0.5 * sqrt(trace(R_bf) + 1);
q_vec = (1/4*q0) * [R_bf(2,3) - R_bf(3,2);
                     R_bf(3,1) - R_bf(1,3);
                     R_bf(1,2) - R_bf(2,1)];
% q_bf = [q0;q_vec];

soln = solve(q_bf == [q0;q_vec],[mx my mz])