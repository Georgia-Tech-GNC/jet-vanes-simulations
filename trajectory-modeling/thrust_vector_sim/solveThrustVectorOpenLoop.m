function log = solveThrustVectorOpenLoop(mcConfig,numIters,calcXdots)
% Solve open loop thrust vector rocket model for a number of iterations.
%
%
%
%

% setup
tic
log(numIters) = struct();

% main iter loop
for iter = 1:numIters
    fprintf('Simulating thrust vector open loop trajectory: Run %d out of %d\n',iter,numIters)

    config = mcConfig;
    