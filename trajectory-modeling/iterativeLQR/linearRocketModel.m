function [xDot, log] = linearRocketModel(t,x,A,B)
% linearRocketModel

%% Print time to 2ndary terminal
% persistent terminalCounter resetTerminalCounter;
% 
% if isempty(terminalCounter)
%     terminalCounter = 0;
% end
% 
% if isempty(resetTerminalCounter)
%     resetTerminalCounter = 0;
% end
% 
% terminalCounter = terminalCounter + 1;
% resetTerminalCounter = resetTerminalCounter + 1;
% 
% if resetTerminalCounter >= 3000
%      tprintf('linearRocketModel');
%      resetTerminalCounter = 0;
% end
% 
% if terminalCounter >= 100
%     tprintf('linearRocketModel',num2str(t));
%     terminalCounter = 0;
% end


%% Extract config variables
A = config.A;
B = config.B;
u = config.u; % [Mroll Mpitch T]

%% Define state
vx = x(1);
vy = x(2);
vz = x(3);
q0 = x(4);
q1 = x(5);
q2 = x(6);
q3 = x(7);
wx = x(8);
wy = x(9);
wz = x(10);

% if runClosedLoop
%     r = interp1(tSpan,refAtd,t);
%     uExt = interp1(tSpan,uSpan,t);
%     u = r' - K*x + uExt';
% else
%     Mx = interp1(tSpan,uSpan(:,1),t);
%     My = interp1(tSpan,uSpan(:,2),t);
%     Mz = interp1(tSpan,uSpan(:,3),t);
%     u = [Mx;My;Mz];
end

xDot = config.A*x + config.B*u;

% add to log
log.u = u;

% toc

end