% tries to fit the data to a polynomial, use on px and vx points in
% residual
% if the px/vx residuals are consistently positive, the drift is negative, and vice
% versa
function[degree,coefficients] = DriftApprox(info,portions,endpoint)
    degree = 0;
    coefficients = [0,0,0,0,0];
    domain = length(info);
    subdomain = floor(domain/portions);
    startpoint = 1 + endpoint - length(info); % gives us the true timestamps, not just the indices in info


    delta_y = zeros(portions - 1,1);
    delta_2_y = zeroes(portions - 2,1);
    delta_3_y = zeros(portions - 3,1);

    
    for i = 1:portions - 1
        delta_y(i) = info((i+1)*subdomain) - info(i*subdomain); % first difference, domain/15 timesteps apart
    end

    for i = 1:portions - 2
        delta_2_y(i) = delta_y(i+1) - delta_y(i); % second difference
    end
    
    quadratic = 1;
    avg = mean(delta_2_y);
    for i = 1:portions - 2 % check if the second differences are almost the same --> quadratic
        if (delta_2_y(i) < 0.5*avg) || (delta_2_y(i) > 1.5 * avg)
            quadratic = 0;
            break;
        end
    end
    if quadratic == 1 % want coefficients in ax^2 + bx + c
        points = [info(1), info(floor(2*length(info)/3)), info(length(info))]; % list of 3 points for 3 unknowns

        t1 = startpoint; % make this easier to write
        t2 = floor(2*length(info)/3 + endpoint - length(info));
        t3 = endpoint;
        y1 = info(1);
        y2 = info(floor(2*length(info)/3));
        y3 = info(length(info));

        %analytic solution using the three points from ChatGPT, giving an
        %approximation for the residuals
        a = (y1 * (t2 - t3) + y2 * (t3 - t1) + y3 * (t1 - t2)) / ((t1 - t2) * (t1 - t3) * (t2 - t3));
        b = (y1 * (t3^2 - t2^2) + y2 * (t1^2 - t3^2) + y3 * (t2^2 - t1^2)) / ((t1 - t2) * (t1 - t3) * (t2 - t3));
        c = (y1 * (t2 * t3 * (t2 - t3)) + y2 * (t3 * t1 * (t3 - t1)) + y3 * (t1 * t2 * (t1 - t2))) / ((t1 - t2) * (t1 - t3) * (t2 - t3));


        



