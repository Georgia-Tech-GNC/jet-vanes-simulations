%% Script for calculating ground EKF functions

% Define state variables
syms abx aby abz abrx abry abrz gbx gby gbz gbrx gbry gbrz mbx mby mbz mbrx mbry mbrz

% Define other stuff
syms dt ax ay az gx gy gz mx my mz mx0 my0 mz0

state = [abx aby abz abrx abry abrz gbx gby gbz gbrx gbry gbrz mbx mby mbz mbrx mbry mbrz];
state_transition_fn = [abx + dt*abrx;
                       aby + dt*abry;
                       abz + dt*abrz;
                       abrx;
                       abry;
                       abrz;
                       gbx + dt*gbrx;
                       gby + dt*gbry;
                       gbz + dt*gbrz;
                       gbrx;
                       gbry;
                       gbrz;
                       mbx + dt*mbrx;
                       mby + dt*mbry;
                       mbz + dt*mbrz;
                       mbrx;
                       mbry;
                       mbrz];
state_transition_jacob = jacobian(state_transition_fn,state);

measurement = [ax;ay;az;gx;gy;gz;mx;my;mz];
observation_fn = [0 + abx;
                  0 + aby;
                  9.81 + abz;
                  0 + gbx;
                  0 + gby;
                  0 + gbz;
                  mx0 + mbx;
                  my0 + mby;
                  mz0 + mbz];
observation_jacob = jacobian(observation_fn,state);
