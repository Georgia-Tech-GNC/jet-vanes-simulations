% Function to pass the sigma points into the measurement space
function[measurementSigmaPoints] = measurementFunction3State(sigmaPoints,num_states)

measurementSigmaPoints = zeros(3,2*num_states+1); % MUST PUT # OF MEASUREMENTS FOR X
measurementSigmaPoints(1,1:end) = sigmaPoints(1,1:end);
measurementSigmaPoints(2,1:end) = sigmaPoints(2,1:end);
measurementSigmaPoints(3,1:end) = sigmaPoints(3,1:end);
end