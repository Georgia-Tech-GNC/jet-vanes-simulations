function [x2f, v2f, a2f] = state2imu(wbfb, x1f, v1f, a1f, qbf, r12b, v12b)
   
   qfb = quatconj(qbf);

   % Assumptions
   a12b = 0;
   wfib = 0;
   alphabfb = 0;
   
   x2f = x1f - quat_rotate(qfb', r12b')';
   v2f = v1f - quat_rotate(qfb', (v21b + cross(wbfb,r12b))')';
   a2f = a1f - quat_rotate(qfb', (a21b + cross(wbfb, r12b + 2*v21b) + cross(alphabfb, r12b))')';

end