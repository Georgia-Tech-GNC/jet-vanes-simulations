% Global MATLAB environment set up
clear;clc;close all

fprintf('Setting up jet vanes simulations project...\n');

restoredefaultpath;

% Add custom modules to path
fprintf('Adding paths...\n');

addpath('trajectory-modeling');
addpath('trajectory-modeling/tools');

addpath('state-estimation');
addpath('state-estimation/tools');
addpath('state-estimation/sensor_models');

addpath('data');

GLOBAL_FLAG.dense_output = false;

if ~RESTOREDEFAULTPATH_EXECUTED
    fprintf('ERROR: Setup failed, please restart MATLAB\n');
else
    GLOBAL_FLAG_SETUP = true;
    fprintf('Jet vanes simulations project set up successfully!\n');
end
