function [thrust_curve, burn_time] = generate_thrust_curve(Tmax, burn_time)
%UNTITLED Summary of this function goes here
%   Detailed explanation goes here
thrust_curve = [Tmax %0 seconds
                0.776*Tmax %1 second
                0.72*Tmax %2 seconds
                0.715*Tmax %3 seconds
                0.70*Tmax %4 seconds
                0.635*Tmax %5 seconds
                0.605*Tmax %6 seconds
                0.541*Tmax %7 seconds
                0.466*Tmax %8 seconds
                0.358*Tmax %9 seconds
                0.287*Tmax %10 seconds
                0.188*Tmax %11 seconds
                0.127*Tmax %12 seconds
                0.071*Tmax]; %13 seconds

burn_time = burn_time;

%Data is roughly for Aerotech N1000W motor from www.thrustcurve.org
%Burn time 13.1 seconds
%Each entry in the array is the burn time at (index - 1) seconds
end