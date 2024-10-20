% Assuming matrices are stored in a cell array named 'K' with 150 rows
% For example: K{1}, K{2}, ..., K{150}

% Initialize an empty array to hold the output
combinedMatrices = [];

% Loop through the cell array to reshape each matrix into a row
for i = 1:length(K)
    % Reshape the matrix into a row vector
    rowVector = K{i}(:)';  % Transpose to make it a row
    combinedMatrices = [[combinedMatrices; rowVector]];  % Append to combined array
end

% Export the combined array to CSV
writematrix(combinedMatrices, 'combined_matrices.csv');
