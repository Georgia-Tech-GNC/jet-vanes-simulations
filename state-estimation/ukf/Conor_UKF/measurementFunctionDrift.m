% Function to pass the sigma points into the measurement space
function[measurementSigmaPoints] = measurementFunctionDrift(sigmaPoints,num_states)

measurementSigmaPoints = zeros(9,2*num_states+1); % MUST PUT # OF MEASUREMENTS FOR X
measurementSigmaPoints(1,1:end) = sigmaPoints(1,1:end);
measurementSigmaPoints(2,1:end) = sigmaPoints(2,1:end);
measurementSigmaPoints(3,1:end) = sigmaPoints(3,1:end);
measurementSigmaPoints(4,1:end) = sigmaPoints(4,1:end);
measurementSigmaPoints(5,1:end) = sigmaPoints(5,1:end);
measurementSigmaPoints(6,1:end) = sigmaPoints(6,1:end);
measurementSigmaPoints(7,1:end) = sigmaPoints(7,1:end);
measurementSigmaPoints(8,1:end) = sigmaPoints(8,1:end);
measurementSigmaPoints(9,1:end) = sigmaPoints(9,1:end);

end