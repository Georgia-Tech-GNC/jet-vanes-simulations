function ekf = make_ekf_struct(nx,nz,nu,x_n,u,G,z,P_n,Q,R)
%make_ekf_struct Makes ekf struct

%% General variables
ekf.g = 9.81 % gravity at surface

%% Dimensions
ekf.nx = nx; % number of states
tekf.nz = nz; % number of measurements
tekf.nu = nu; % number of control inputs

%% Core variables
ekf.x_n = zeros([nx,1]); % current state x_n,n (nx by 1)
ekf.u = u; % control input u_n (nu by 1)
ekf.G = G; % control matrix G (nx by nu)
ekf.z = zeros([nz,1]); % measurement z_n (nz by 1)

ekf.x_prev = zeros([nx,1]); % previously predicted state x_n,n-1 (nx by 1)
ekf.P_prev = zeros(nx); % previously predicted estimate covariance P_n,n-1 (nx by nx)

ekf.x_next = zeros([nx,1]); % predicted future state x_n+1,n (nx by 1)
ekf.P_next = zeros(nx); % predicted future estimate covariance P_n+1,n (nx by nx)

%% Intermediate variables
ekf.K_n = zeros([nx,nz]); % kalman gain Kn (nx by nz)
ekf.f = zeros([nx,1]);% state transition fn (nx by 1)
ekf.dfdx = zeros([nx,nx]); % linearized state transition fn (nx by nx)
ekf.h = zeros([nz,1]); % observation fn (nz by 1)
ekf.dhdx = zeros([nz,nx]); % linearized observation fn (nz by nx)

% Covariance
ekf.P_n = P_n;
ekf.Q = Q;
ekf.R = R
    
end