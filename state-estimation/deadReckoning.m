function [x, v, q] = deadReckoningEstimate(accelBody, angVel, q_bf, dt)
    % X is the estimate of the position state vector.
    % q is the estimate of the quaternion state vector.

    % q_bf is the quaternion from the flat to body frame.

    % Convert the aceelBody to accelFlat.
    q_fb = q_bf.inverse();
    accelFlat = q_fb.rotate(accelBody);

    % Integrate the acceleration to get the velocity.
    % Integrate the velocity to get the position.
    x = zeros(length(accelFlat),3);
    v = zeros(length(accelFlat),3);
    for i = 2:length(accelFlat)
        v(i,:) = v(i-1,:) + accelFlat(i-1,:)*dt;
        x(i,:) = x(i-1,:) + v(i-1,:)*dt + 0.5*accelFlat(i-1,:)*dt^2;
    end

    % Integrate the angular velocity to get the quaternion.
    q = [q_bf(1,:); zeros(length(q_bf)-1,3)];
    for i = length(q_bf)
        curr_q = q(i,:);
        omega = angVel(i,:);
        new_omega = [cos(norm(omega)*dt/2)*eye(4) + sin(norm(omega)*dt/2)*omegaOperator(omega)/norm(omega)] * curr_q;
        q(i+1,:) = new_omega;
    end

end

function mat = omegaOperator(omega)
    mat = [0 -omega(1) -omega(2) -omega(3);
           omega(1) 0 omega(3) -omega(2);
           omega(2) -omega(3) 0 omega(1);
           omega(3) omega(2) -omega(1) 0];
end