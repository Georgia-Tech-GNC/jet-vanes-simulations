function x_next = predict_state(ekf)
%predict_state Predicts future state

x_next = ekf.f + ekf.G * ekf.u;

end