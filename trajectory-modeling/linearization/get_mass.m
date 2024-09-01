function [m]= get_mass(t)

burn_time = 13.1; % seconds
frac_burn_time = t/burn_time; 

m_0 = 55.9098 + 8.293; % kg
m_f = 55.9098;

m = (1 - frac_burn_time)*m_0 + frac_burn_time*m_f;

end