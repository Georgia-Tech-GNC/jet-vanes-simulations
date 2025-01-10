% Fuction to pass sigma points through the process model
% dt is epoch time, time_elapsed is total time
function[processSigmaPoints] = processModel(sigmaPoints,num_states,dt,time_elapsed)

    % Empty matrix to store sigma points, each column is one point
    processSigmaPoints = zeros(num_states,2*num_states+1);


    wetMOI = [0.2109 0 0; 0 21.1212 0; 0 0 21.1202];
    dryMOI = [0.2036 0 0; 0 18.99 0; 0 0 18.988];
    wetMass = 38.87;
    dryMass = 30.96;
    finalCG = 2.34;
    initialCG = 2.433;
    burn_time = 13.1;
    Ib = wetMOI - ((wetMOI - dryMOI)/burnTime) .* time_elapsed;
    inv_Ib = inv(Ib);
    m = wetMass - ((wetMass - dryMass)/burnTime) * time_elapsed; %mass
    CG = CG0 - ((CG0 - finalCG)/burnTime) * time_elapsed; %center of gravity
    rho = 0.0023769 .* (1 - 6.877e-6 .* px).^4.25588; %air density
    g = 9.81;
    a = atan(vy,vx); %angle of attack
    v = sqrt(vx^2 + vy^2 + vz^2); %magnitude of velocity
    Lmag = 0.193088*rho*v^2*a / (3.59306 + sqrt(1 - (v/1097.40)^2)) + 1.22718*rho*v^2*asin(wz*(10.3264-CG)/v) / (1+sqrt(1+0.797628*(1-(v/1116.45)^2)));
    D_a = 0.46875*rho*v^2*(0.00253*a^2+0.13932);

    %Quaternion rotation matrix and its inverse
    R = [2*(q0^2+q1^2)-1 2*(q1*q2-q0*q3) 2*(q1*q3+q0*q2); 2*(q1*q2+q0*q3) 2*(q0^2+q2^2)-1 2*(q2*q3-q0*q1); 2*(q1*q3-q0*q2) 2*(q2*q3+q0*q1) 2*(q0^2+q3^2)-1];
    inv_R = inv(R);
    
    
    
    %Using x_prediction = x_0 + x_dot * dt w/ equations for x_dot in linearRocketModel
    processSigmaPoints(1,1:end) = sigmaPoints(1,1:end) + (vx*inv_R(1,1) + vy*inv_R(1,2) + vz*inv_R(1,3))*dt;
    processSigmaPoints(2,1:end) = sigmaPoints(2,1:end) + (vx*inv_R(2,1) + vy*inv_R(2,2) + vz*inv_R(2,3))*dt;
    processSigmaPoints(3,1:end) = sigmaPoints(3,1:end) + (vx*inv_R(3,1) + vy*inv_R(3,2) + vz*inv_R(3,3))*dt;
    processSigmaPoints(4,1:end) = sigmaPoints(4,1:end) + ((Lmag*sin(a) - D_a*cos(a) + 0.92*T - m*g*(2*(q0^2+q1^2)-1))/m + wz*vy-wy*vz)*dt;
    processSigmaPoints(5,1:end) = sigmaPoints(5,1:end) + ((-Lmag*cos(a) - D_a*sin(a) - 2*m*g*(q1*q2+q0*q3))/m + wx*vz-wz*vx)*dt;
    processSigmaPoints(6,1:end) = sigmaPoints(6,1:end) + (-2*m*g*(q1*q3-q0*q2)/m + wy*vx-wx*vy)*dt;
    processSigmaPoints(7,1:end) = sigmaPoints(7,1:end) + (wbf_b_dot(1))*dt;
    processSigmaPoints(8,1:end) = sigmaPoints(8,1:end) + (wbf_b_dot(2))*dt;
    processSigmaPoints(9,1:end) = sigmaPoints(9,1:end) + (wbf_b_dot(3))*dt;
    processSigmaPoints(10,1:end) = sigmaPoints(10,1:end) + (0.5 * (-wx*q1 - wy*q2 - wz*q3))*dt;
    processSigmaPoints(11,1:end) = sigmaPoints(11,1:end) + (0.5 * (wx*q0 + wz*q2 - wy*q3))*dt;
    processSigmaPoints(12,1:end) = sigmaPoints(12,1:end) + (0.5 * (wy*q0 - wz*q1 + wx*q3))*dt;
    processSigmaPoints(13,1:end) = sigmaPoints(13,1:end) + (0.5 * (wz*q0 + wy*q1 - wx*q2))*dt;

end
