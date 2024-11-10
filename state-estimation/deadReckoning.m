function [x, v, q] = deadReckoning(accelFlat, angVel, q_bf, dt)
    % X is the estimate of the position state vector.
    % q is the estimate of the quaternion state vector.

    % Integrate the acceleration to get the velocity.
    % Integrate the velocity to get the position.
    x = zeros(length(accelFlat),3);
    v = zeros(length(accelFlat),3);
    for i = 2:length(accelFlat)
        v(i,:) = v(i-1,:) + accelFlat(i-1,:)*dt;
        x(i,:) = x(i-1,:) + v(i-1,:)*dt + 0.5*accelFlat(i-1,:)*dt^2;
    end

    % Integrate the angular velocity to get the quaternion.
    q = zeros(length(q_bf),4);
    q(1,:) = q_bf(1,:);
    [r,c] = size(q_bf);
    for i = 1:r
        curr_q = q(i,:);
        omega = angVel(i,:);
        norm_omega = norm(omega);
        if norm_omega == 0
            norm_omega = 1e-3;
        end
        new_q = [cos(norm_omega*dt/2)*eye(4) + sin(norm_omega*dt/2)*omegaOperator(omega)/norm_omega] * curr_q';
        q(i+1,:) = new_q' / norm(new_q);
    end

end

function mat = omegaOperator(omega)
    mat = [0 -omega(1) -omega(2) -omega(3);
           omega(1) 0 omega(3) -omega(2);
           omega(2) -omega(3) 0 omega(1);
           omega(3) omega(2) -omega(1) 0];
end