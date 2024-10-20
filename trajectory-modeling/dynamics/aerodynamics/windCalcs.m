% Developing wind moment characterization for jet vanes

% wind speed

% wind pressure
p_wind = 0.00256 * (v_wind^2); % psf, mph
p_wind = p_wind * 47.88;  % convert to N/m^2 (1 psf = 47.88 N/m^2)

% wind force
