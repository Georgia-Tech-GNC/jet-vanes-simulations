% Fuction to pass sigma points through the process model
% dt is epoch time, time_elapsed is total time
function[processSigmaPoints] = processModel3State(sigmaPoints,num_states,dt,x)
    
    % Empty matrix to store sigma points, each column is one point
    processSigmaPoints = zeros(num_states,2*num_states+1);

  
    
    
    %Using x_prediction = x_0 + x_dot * dt w/ equations for x_dot in linearRocketModel
    processSigmaPoints(1,1:end) = sigmaPoints(1,1:end) + x(2)*dt + 0.5*x(3)*(dt^2); % x = x0 + v0*t + 0.5a*t
    processSigmaPoints(2,1:end) = sigmaPoints(2,1:end) + x(3)*dt; %v
    processSigmaPoints(3,1:end) = sigmaPoints(3,1:end); %a, constant
  

end
