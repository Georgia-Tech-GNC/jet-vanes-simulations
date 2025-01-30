%Initialization
num_states = 13;

% states = [px py pz vx vy vz q0 q1 q2 q3 wx wy wz]'

state = [px; py; pz; vx; vy; vz; q0; q1; q2; q3; wx; wy; wz];

state(1) = 0;
state(2) = 0;
state(3) = 0;
state(4) = 0;
state(5) = 0;
state(6) = 0;
state(7) = 1;
state(8) = 0;
state(9) = 0;
state(10) = 0;
state(11) = 0;
state(12) = 0;
state(13) = 0;
id_matrix = eye(num_states);

covariance = 0.1 * id_matrix;




function[predicted_state,predicted_cov] = predict(state, covariance, time_elapsed)
    syms dt R inv_R a MA_b_CG0 Mo rho CG m v T g Ib inv_Ib wbf_b_dot wetMOI dryMOI dryMass wetMass burn_time initialCG finalCG Lmag D_a 
    syms px py pz vx vy vz q0 q1 q2 q3 wx wy wz
    syms px_p py_p pz_p vx_p vy_p vz_p q0_p q1_p q2_p q3_p wx_p wy_p wz_p

    dt = 0.01;
    
    px = state(1); %position
    py = state(2);
    pz = state(3);
    vx = state(4); %velocity
    vy = state(5);
    vz = state(6);
    q0 = state(7); %quaternion 
    q1 = state(8);
    q2 = state(9);
    q3 = state(10);
    wx = state(11); %angular velocity
    wy = state(12);
    wz = state(13);

    
    %other variables required

    % THRUST HERE
    wetMOI = [0.2109 0 0; 0 21.1212 0; 0 0 21.1202];
    dryMOI = [0.2036 0 0; 0 18.99 0; 0 0 18.988];
    wetMass = 38.87;
    dryMass = 30.96;
    finalCG = 2.34;
    initialCG = 2.433;
    burn_time = 13.1;
    Ib = wetMOI - ((wetMOI - dryMOI)/burn_time) .* time_elapsed;
    m = wetMass - ((wetMass - dryMass)/burn_time) * time_elapsed; %mass
    CG = CG0 - ((CG0 - finalCG)/burnTime) * time_elapsed; %center of gravity
    rho = 0.0023769 .* (1 - 6.877e-6 .* px).^4.25588; %air density
    g = 9.81;
    a = atan(vy,vx); %angle of attack
    v = sqrt(vx^2 + vy^2 + vz^2); %magnitude of velocity
    Lmag = 0.193088*rho*v^2*a / (3.59306 + sqrt(1 - (v/1097.40)^2)) + 1.22718*rho*v^2*asin(wz*(10.3264-CG)/v) / (1+sqrt(1+0.797628*(1-(v/1116.45)^2)));
    D_a = 0.46875*rho*v^2*(0.00253*a^2+0.13932);
    Mo = (a .* ((4.12421 ./ (27.81553 + 16.83430 .* sqrt(1 - (v./1097.40).^2))) + -0.00014 .* a + 0.01273)) * 0.6375*rho*v^2;
    MA_b_CG0 = [0;0;Mo];
    %Quaternion rotation matrix and its inverse
    R = [2*(q0^2+q1^2)-1 2*(q1*q2-q0*q3) 2*(q1*q3+q0*q2); 2*(q1*q2+q0*q3) 2*(q0^2+q2^2)-1 2*(q2*q3-q0*q1); 2*(q1*q3-q0*q2) 2*(q2*q3+q0*q1) 2*(q0^2+q3^2)-1];
    inv_R = inv(R);

    %[wx_dot; wy_dot; wz_dot]
    wbf_b_dot = Ib\[Ib(2,2)*wy*wz-Ib(3,3)*wy*wz;Ib(3,3)*wx*wz-Ib(1,1)*wx*wz;Mo+Ib(1,1)*wx*wy-Ib(2,2)*wx*wy];
    
    
    
    %Using x_prediction = x_0 + x_dot * dt w/ equations for x_dot in linearRocketModel
    
    px_p = px + (vx*inv_R(1,1) + vy*inv_R(1,2) + vz*inv_R(1,3))*dt;
    py_p = py + (vx*inv_R(2,1) + vy*inv_R(2,2) + vz*inv_R(2,3))*dt;
    pz_p = pz + (vx*inv_R(3,1) + vy*inv_R(3,2) + vz*inv_R(3,3))*dt;
    vx_p = vx + ((Lmag*sin(a) - D_a*cos(a) + 0.92*T - m*g*(2*(q0^2+q1^2)-1))/m + wz*vy-wy*vz)*dt;
    vy_p = vy + ((-Lmag*cos(a) - D_a*sin(a) - 2*m*g*(q1*q2+q0*q3))/m + wx*vz-wz*vx)*dt;
    vz_p = vz + (-2*m*g*(q1*q3-q0*q2)/m + wy*vx-wx*vy)*dt;
    q0_p = q0 + (0.5 * (-wx*q1 - wy*q2 - wz*q3))*dt;
    q1_p = q1 + (0.5 * (wx*q0 + wz*q2 - wy*q3))*dt;
    q2_p = q2 + (0.5 * (wy*q0 - wz*q1 + wx*q3))*dt;
    q3_p = q3 + (0.5 * (wz*q0 + wy*q1 - wx*q2))*dt;
    wx_p = wx + (wbf_b_dot(1))*dt;
    wy_p = wy + (wbf_b_dot(2))*dt;
    wz_p = wz + (wbf_b_dot(3))*dt;

    predicted_state = [px_p;py_p;pz_p;vx_p;vy_p;vz_p;q0_p:q1_p;q2_p:q3_p;wx_p;wy_p;wz_p];


    %predicted covariance
    syms alpha beta kappa lambda
    alpha = 0.5;
    beta = 2.0;
    kappa = -10.0; %3 - num_states
    lambda = alpha^2*(3) - 13;

    %weights and sigma points
    
    X_0 = predicted_state;


