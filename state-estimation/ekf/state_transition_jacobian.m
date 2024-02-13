function dfdx = state_transition_jacobian(ekf)
%state_transition_jacobian Calculates state transition jacobian
    % Simple 1dof translation rocket model

df1dx1 = 1;
df1dx2 = ekf.time_step;
df2dx1 = 0;
df2dx2 = 1;

dfdx = [df1dx1 df1dx2; df2dx1 df2dx2];

end