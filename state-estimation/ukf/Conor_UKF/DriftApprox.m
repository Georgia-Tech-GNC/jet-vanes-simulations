% tries to fit the data to a polynomial, use on px and vx points in
% residual
% if the px/vx residuals are consistently positive, the drift is negative, and vice
% versa
function[degree,coefficients] = Fitter(info,portions,endpoint)
    degree = 0;
    coefficients = [0,0,0,0];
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

    for i = 1:portions - 3
        delta_3_y(i) = delta_2_y(i+1) - delta_2_y(i);
    end
    
    linear = 1;
    avg = mean(delta_y);
    for i = 1:portions - 2 % check if the first differences are almost the same --> linear
        if (delta_y(i) < 0.5*avg) || (delta_y(i) > 1.5 * avg)
            linear = 0;
            break;
        end
    end

    if linear == 1 % want coefficients in ax + b
        points = [info(1), info(end)]; % list of 2 points for 2 unknowns
        t1 = startpoint;
        t2 = endpoint;
        y1 = info(1);
        y2 = info(end);
        % solving the system
        a = (y2 - y1)/(t2 - t1);
        b = (t2*y1 - t1*y2)/(t2-t1);
        coefficients(3) = a;
        coefficients(4) = b;
    end


    if linear == 0
        quadratic = 1;
        avg = mean(delta_2_y);
        for i = 1:portions - 2 % check if the second differences are almost the same --> quadratic
            if (delta_2_y(i) < 0.5*avg) || (delta_2_y(i) > 1.5 * avg)
                quadratic = 0;
                break;
            end
        end

        if quadratic == 1 % want coefficients in ax^2 + bx + c
            points = [info(1), info(floor(length(info)/2)), info(end)]; % 3 points and 3 unknowns

            t1 = startpoint; % make this easier to write
            t2 = floor(length(info)/2 + endpoint - length(info));
            t3 = endpoint;
            y1 = info(1);
            y2 = info(floor(length(info)/2));
            y3 = info(end);

            %analytic solution using the three points from ChatGPT, giving an
            %approximation for the residuals
            a = (y1 * (t2 - t3) + y2 * (t3 - t1) + y3 * (t1 - t2)) / ((t1 - t2) * (t1 - t3) * (t2 - t3));
            b = (y1 * (t3^2 - t2^2) + y2 * (t1^2 - t3^2) + y3 * (t2^2 - t1^2)) / ((t1 - t2) * (t1 - t3) * (t2 - t3));
            c = (y1 * (t2 * t3 * (t2 - t3)) + y2 * (t3 * t1 * (t3 - t1)) + y3 * (t1 * t2 * (t1 - t2))) / ((t1 - t2) * (t1 - t3) * (t2 - t3));
            degree = 2;
            coefficients(2) = a;
            coefficients(3) = b;
            coefficients(4) = c;

        if quadratic == 0
            cubic = 1;
            avg = mean(delta_3_y);
            for i = 1:portions - 2 % check if the third differences are almost the same --> cubic
                if (delta_3_y(i) < 0.5*avg) || (delta_3_y(i) > 1.5 * avg)
                    cubic = 0;
                    break;
                end
            end
            if cubic == 1
                points = [info(1),info(floor(length(info)/3)),info(floor(2*length(info)/3)),info(end)];
                % 4 points for 4 unknowns in ax^3 + bx^2 + cx + d
                t1 = startpoint;
                t2 = floor(length(info)/3) + endpoint - length(info);
                t3 = floor(2*length(info)/3) + endpoint - length(info);
                t4 = endpoint;
                y1 = info(1);
                y2 = info(floor(length(info)/3));
                y3 = info(floor(2*length(info)/3));
                y4 = info(end);

                %analytical solution

            end
        end
    end
end
        
   


      
        


        



