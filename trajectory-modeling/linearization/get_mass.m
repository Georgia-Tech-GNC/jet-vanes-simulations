function [m]= get_mass(t)

burn_time = 13.1; % seconds
frac_burn_time = t/burn_time; 

m_0 = 37.376; % kg
m_f = 29.45;

m = (1 - frac_burn_time)*m_0 + frac_burn_time*m_f;

end