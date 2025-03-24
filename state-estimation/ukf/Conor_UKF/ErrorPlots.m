%% run Fitter
% trying to find k in k*drift = y_px
ratios = zeros(1201,1);
for i = 1:1201
    %y_px_val = coefficients(1)*i^3 + coefficients(2)*i^2 + coefficients(3)*i + coefficients(4);
    y_px_val = data.y_px(i);
    drift_px = 15 + .2*i;
    ratios(i) = y_px_val/drift_px;
end

[degree, coefficients] = Fitter(ratios,1201); % model k
degree
coefficients

%% y_mag
subplot(1,2,1)
plot(data.t,real(data.y_mag(1,:)));
title('Residual Magnitude')
axis square
%% px residual/error
subplot(1,2,1)
plot(data.t,data.y_px);
title('px residual')
axis square

subplot(1,2,2)
plot(data.t,data.px_e);
title('px Error')
axis square

%% px drifted vs actual
figure(1)
subplot(1,2,1)
plot(data.t,data.px,'r-',copylog.loggedData.time,copylog.loggedData.posFlat(:,1),'k-',timeStamps', simulatedPosition(:,1),'b-');
title('px drifted vs actual')
legend('UKF','Expected','Sensor','Location','best')
axis square
%% vx residual/error
subplot(1,2,1)
plot(data.t,data.y_vx);
title('vx residual')
axis square

subplot(1,2,2)
plot(data.t,data.vx_e);
title('vx Error')
axis square
%% error mag
error = [ 
    data.px(1,:) - copylog.loggedData.posFlat(:,1)'; 
    data.py(1,:) - copylog.loggedData.posFlat(:,2)'; 
    data.pz(1,:) - copylog.loggedData.posFlat(:,3)'; 
    data.vx(1,:) - copylog.loggedData.velBody(:,1)'; 
    data.vy(1,:) - copylog.loggedData.velBody(:,2)'; 
    data.vz(1,:) - copylog.loggedData.velBody(:,3)'; 
    data.wx(1,:) - copylog.loggedData.angVel(:,1)'; 
    data.wy(1,:) - copylog.loggedData.angVel(:,2)'; 
    data.wz(1,:) - copylog.loggedData.angVel(:,3)'; 
    data.q0(1,:) - copylog.loggedData.q_bf(:,1)'; 
    data.q1(1,:) - copylog.loggedData.q_bf(:,2)'; 
    data.q2(1,:) - copylog.loggedData.q_bf(:,3)'; 
    data.q3(1,:) - copylog.loggedData.q_bf(:,4)';  
];  

subplot(1,2,1)
plot(data.t, vecnorm(error)); % Compute norm along rows (each time step) - ChatGPT
title('Error Magnitude')
grid on
axis square

%% py error
subplot(1,2,1)
plot(data.t,data.py_e);
title('py Error')
axis square

%% pz error
subplot(1,2,1)
plot(data.t,data.pz_e);
title('pz Error')
axis square

%% vy error
subplot(1,2,1)
plot(data.t,data.vy_e);
title('vy Error')
axis square

%% vz error
subplot(1,2,1)
plot(data.t,data.vz_e);
title('vz Error')
axis square

%% wx error
subplot(1,2,1)
plot(data.t,data.wx_e);
title('wx Error')
axis square

%% wy error
subplot(1,2,1)
plot(data.t,data.wy_e);
title('wy Error')
axis square

%% wz error
subplot(1,2,1)
plot(data.t,data.wz_e);
title('wz Error')
axis square

%% q0 error
subplot(1,2,1)
plot(data.t,data.q0_e);
title('q0 Error')
axis square

%% q1 error
subplot(1,2,1)
plot(data.t,data.q1_e);
title('q1 Error')
axis square

%% q2 error
subplot(1,2,1)
plot(data.t,data.q2_e);
title('q2 Error')
axis square

%% q3 error
subplot(1,2,1)
plot(data.t,data.q3_e);
title('q3 Error')
axis square