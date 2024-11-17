function BigXi = getBigXi(q)
%% getBigXi Equation 2.88 of Fundamentals of Spacecraft ADCS
%
% Note: Textbook quaternion convention is [qx qy qz qw], while
% getBigXi convention is [qw qx qy qz]

BigXi = [q(1) -q(4) q(3);
         q(4) q(1) -q(2);
         -q(3) q(2) q(1);
         -q(2) -q(3) -q(4)];
    
end