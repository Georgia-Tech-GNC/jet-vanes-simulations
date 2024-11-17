function BigOmega = getBigOmega(w)
%% getBigOmega
%
% Note: Textbook quaternion convention is [qx qy qz qw], while
% getBigXi convention is [qw qx qy qz]

BigOmega = [0 -w(1) -w(2) -w(3);
         w(1) 0 w(3) -w(2);
         w(2) -w(3) 0 w(1);
         w(3) w(2) -w(1) 0];
        
end