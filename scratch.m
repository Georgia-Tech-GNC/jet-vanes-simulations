clear;clc
syms q0 q1 q2 q3 a_bx a_by a_bz dt px py pz vx vy vz


q_bf = [q0;q1;q2;q3];
q_fb = [q0;-q1;-q2;-q3];

a_b = [a_bx; a_by; a_bz];
R = [2*(q_fb(1)^2 + q_fb(2)^2) - 1,  2*(q_fb(2)*q_fb(3) - q_fb(1)*q_fb(4)),      2*(q_fb(2)*q_fb(4) + q_fb(1)*q_fb(3));
         2*(q_fb(2)*q_fb(3) + q_fb(1)*q_fb(4)),      2*(q_fb(1)^2 + q_fb(3)^2) - 1,  2*(q_fb(3)*q_fb(4) - q_fb(1)*q_fb(2));
         2*(q_fb(2)*q_fb(4) - q_fb(1)*q_fb(3)),      2*(q_fb(3)*q_fb(4) + q_fb(1)*q_fb(2)),      2*(q_fb(1)^2 + q_fb(4)^2) - 1];

velFlat_n = R * [vx;vy;vz];%quat_rotate(quatconj(atdf.q_current), [ekf.x_n(2); ekf.x_n(4); ekf.x_n(6)]);

f1 = px + velFlat_n(1)*dt;
f2 = vx + dt*a_b(1);
f3 = py + velFlat_n(2)*dt;
f4 = vy + dt*a_b(2);
f5 = pz + velFlat_n(3)*dt;
f6 = vz + dt*a_b(3);

f = [f1;f2;f3;f4;f5;f6];

dfdx = jacobian(f,[px;vx;py;vy;pz;vz])