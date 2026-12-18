% Load Flow Input Data File (3-Bus Sample System)
% Modify this file or create a new one with the same variable names to run
% any N-bus AC power network.

% --- Solver & Base Parameters ---
S_base   = 100;     % System Base Power (MVA)
alpha    = 1.4;     % Gauss-Seidel acceleration factor (typically 1.2 - 1.6; 1.0 = unaccelerated)
tol      = 1e-5;    % Convergence tolerance on max |Delta V| (p.u.)
max_iter = 500;     % Maximum number of iterations

% --- Nodal Shunt Susceptance Data ---
% Set bus_shunt = [] if the network has no nodal shunts.
% Columns: [Bus_No, B_shunt (p.u.)]
%   B_shunt > 0 : Capacitive shunt (injects reactive power)
%   B_shunt < 0 : Inductive shunt (absorbs reactive power)
bus_shunt = [
    3, 0.04
];

% --- Transmission Line Data (Nominal Pi-Model) ---
% Columns: [From_Bus, To_Bus, R (p.u.), X (p.u.), B_total (p.u.)]
%   B_total is the total line charging susceptance (half, j*B_total/2, is placed at each end).
line_data = [
    1, 2, 0.042, 0.168, 0.082;
    2, 3, 0.031, 0.126, 0.062;
    3, 1, 0.031, 0.126, 0.062
];

% --- Bus Data ---
% Bus_Type: 0 = Slack (Reference), 1 = PV (Voltage-Controlled), 2 = PQ (Load)
% Columns:
%   1: Bus_No
%   2: Bus_Type (0, 1, or 2)
%   3: V_mag    (p.u.)  - Specified for Slack/PV; initial guess for PQ (typically 1.0)
%   4: V_ang    (deg)   - Specified for Slack; initial guess for PV/PQ (typically 0)
%   5: P_gen    (p.u.)  - Active power generation
%   6: Q_gen    (p.u.)  - Reactive power generation (for PQ buses with fixed Q_gen)
%   7: P_load   (p.u.)  - Active power load
%   8: Q_load   (p.u.)  - Reactive power load
%   9: Q_min    (p.u.)  - Minimum generator reactive power limit (PV buses only)
%  10: Q_max    (p.u.)  - Maximum generator reactive power limit (PV buses only)
%
% Tip: To test PV-to-PQ bus switching on Bus 2, lower Q_max (e.g., to 0.05).
bus_data = [
    1, 0, 1.04, 0.0, 0.0, 0.0, 0.0, 0.0,  0.0, 0.0;
    2, 1, 1.02, 0.0, 1.0, 0.0, 0.0, 0.0, -0.5, 1.0;
    3, 2, 1.00, 0.0, 0.0, 0.0, 1.2, 0.7,  0.0, 0.0
];
