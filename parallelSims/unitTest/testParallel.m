% clear;clc;close all

% f = parfeval(backgroundPool,@magic,1,3);

tic
n = 200;
A = 500;
a = zeros(1,n);
parfor (i = 1:n,10)
    a(i) = max(abs(eig(rand(A))));
end
toc