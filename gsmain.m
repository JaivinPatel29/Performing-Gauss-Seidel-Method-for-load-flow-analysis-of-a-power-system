% Gauss-Seidel AC Load Flow Solver
% Supports N-bus networks with Slack, PV, and PQ buses, acceleration factor,
% PV-to-PQ reactive power limit switching, branch power flows, and loss analysis.

clear;
clc;

%% 1. Load Input Data & Build Bus Admittance Matrix (Y_bus)
lfdata;                                     % Calls the network & solver data file
bus_data = sortrows(bus_data, 1);           % Ensure bus rows are ordered 1..N

Y_bus   = ybus(line_data, bus_shunt);
n_buses = size(bus_data, 1);
n_lines = size(line_data, 1);

% Extract bus data columns
bus_type = bus_data(:, 2);                  % 0 = Slack, 1 = PV, 2 = PQ
V_spec   = bus_data(:, 3);                  % Specified voltage magnitude (p.u.)
V_ang    = bus_data(:, 4) * (pi / 180);     % Initial voltage angle (rad)
P_gen    = bus_data(:, 5);
Q_gen    = bus_data(:, 6);
P_load   = bus_data(:, 7);
Q_load   = bus_data(:, 8);
Q_min    = bus_data(:, 9);
Q_max    = bus_data(:, 10);

P_net = P_gen - P_load;
Q_net = Q_gen - Q_load;

% Initialize complex bus voltage vector
V = V_spec .* exp(1j * V_ang);

% Track PV-to-PQ Q-limit status: 0 = Normal, -1 = Q_min hit, +1 = Q_max hit
q_limit_flag = zeros(n_buses, 1);

%% 2. Accelerated Gauss-Seidel Iteration Loop
converged   = false;
err_history = zeros(max_iter, 1);
max_err     = inf;

for iter = 1:max_iter
    V_prev = V;

    for m = 1:n_buses
        if bus_type(m) == 0
            % Slack Bus: voltage magnitude and angle are held constant
            continue;
        end

        % Sum_{k ~= m} Y(m,k) * V(k) using latest available voltages
        yv_sum = Y_bus(m, :) * V - Y_bus(m, m) * V(m);

        if bus_type(m) == 2
            % --- PQ (Load) Bus ---
            S_m    = complex(P_net(m), Q_net(m));
            V_calc = (1 / Y_bus(m, m)) * (conj(S_m) / conj(V(m)) - yv_sum);

            % Apply acceleration factor
            V(m)   = V(m) + alpha * (V_calc - V(m));

        elseif bus_type(m) == 1
            % --- PV (Voltage-Controlled) Bus ---
            % Compute reactive power required to maintain V_spec(m)
            V_pv_test  = V_spec(m) * exp(1j * angle(V(m)));
            I_m        = yv_sum + Y_bus(m, m) * V_pv_test;
            Q_net_calc = -imag(conj(V_pv_test) * I_m);
            Q_gen_calc = Q_net_calc + Q_load(m);

            % Enforce generator Q_min / Q_max limits (PV-to-PQ switching)
            if Q_gen_calc < Q_min(m)
                Q_net_use       = Q_min(m) - Q_load(m);
                q_limit_flag(m) = -1;
                is_pq_temp      = true;
            elseif Q_gen_calc > Q_max(m)
                Q_net_use       = Q_max(m) - Q_load(m);
                q_limit_flag(m) = 1;
                is_pq_temp      = true;
            else
                Q_net_use       = Q_net_calc;
                q_limit_flag(m) = 0;
                is_pq_temp      = false;
            end

            S_m = complex(P_net(m), Q_net_use);

            if is_pq_temp
                % Q-limit violated: release voltage magnitude constraint (treat as PQ)
                V_calc = (1 / Y_bus(m, m)) * (conj(S_m) / conj(V(m)) - yv_sum);
                V(m)   = V(m) + alpha * (V_calc - V(m));
            else
                % Within Q-limits: accelerate phase angle while holding |V| = V_spec
                V_calc = (1 / Y_bus(m, m)) * (conj(S_m) / conj(V_pv_test) - yv_sum);
                V_proj = V_spec(m) * exp(1j * angle(V_calc));
                V_acc  = V_pv_test + alpha * (V_proj - V_pv_test);
                V(m)   = V_spec(m) * exp(1j * angle(V_acc));
            end
        end
    end

    % Complex voltage mismatch convergence criterion
    max_err = max(abs(V - V_prev));
    err_history(iter) = max_err;

    if max_err < tol
        converged   = true;
        err_history = err_history(1:iter);
        break;
    end
end

if ~converged
    warning('Gauss-Seidel did not converge within %d iterations (final max |dV| = %.2e).', ...
            max_iter, max_err);
end

%% 3. Post-Convergence Power, Line Flow & Loss Calculations
I_bus  = Y_bus * V;
S_bus  = V .* conj(I_bus);          % Net injected complex power per bus (p.u.)

% Final bus generation (solving for Slack P_gen/Q_gen and PV Q_gen)
P_gen_final = P_gen;
Q_gen_final = Q_gen;
for m = 1:n_buses
    if bus_type(m) == 0
        P_gen_final(m) = real(S_bus(m)) + P_load(m);
        Q_gen_final(m) = imag(S_bus(m)) + Q_load(m);
    elseif bus_type(m) == 1
        Q_gen_final(m) = imag(S_bus(m)) + Q_load(m);
    end
end

% Nodal shunt reactive power injection (positive = capacitive MVAR supplied)
Q_shunt_inj_pu = 0;
if ~isempty(bus_shunt)
    for k = 1:size(bus_shunt, 1)
        b_idx = bus_shunt(k, 1);
        Q_shunt_inj_pu = Q_shunt_inj_pu + bus_shunt(k, 2) * abs(V(b_idx))^2;
    end
end

% Branch power flows and transmission losses (nominal pi-model)
S_from = zeros(n_lines, 1);
S_to   = zeros(n_lines, 1);
S_loss = zeros(n_lines, 1);

for l = 1:n_lines
    fb = line_data(l, 1);
    tb = line_data(l, 2);
    y_series     = 1 / complex(line_data(l, 3), line_data(l, 4));
    y_half_shunt = 1j * line_data(l, 5) / 2;

    I_ft = (V(fb) - V(tb)) * y_series + V(fb) * y_half_shunt;
    I_tf = (V(tb) - V(fb)) * y_series + V(tb) * y_half_shunt;

    S_from(l) = V(fb) * conj(I_ft);
    S_to(l)   = V(tb) * conj(I_tf);
    S_loss(l) = S_from(l) + S_to(l);
end

%% 4. Display Results
fprintf('========================================================================================\n');
fprintf('                      GAUSS-SEIDEL LOAD FLOW ANALYSIS RESULTS\n');
fprintf('========================================================================================\n');
if converged
    fprintf('Status       : CONVERGED in %d iterations\n', iter);
else
    fprintf('Status       : DID NOT CONVERGE (%d iterations)\n', max_iter);
end
fprintf('Base MVA     : %.1f MVA   |   Accel. Factor (alpha): %.2f   |   Tol: %.1e p.u.\n', ...
        S_base, alpha, tol);
fprintf('Final Error  : %.3e p.u.\n\n', max_err);

% --- Bus Voltage & Power Table ---
type_names = {'Slack', 'PV', 'PQ'};
fprintf('--- BUS RESULTS ---\n');
fprintf('%-4s %-6s %9s %11s %11s %12s %11s %12s  %-14s\n', ...
        'Bus', 'Type', '|V| (pu)', 'Angle (deg)', 'P_gen (MW)', 'Q_gen(MVAR)', ...
        'P_load (MW)', 'Q_load(MVAR)', 'Status');
fprintf('%s\n', repmat('-', 1, 98));

for m = 1:n_buses
    if q_limit_flag(m) == 1
        status_str = 'PV->PQ (Qmax)';
    elseif q_limit_flag(m) == -1
        status_str = 'PV->PQ (Qmin)';
    else
        status_str = 'Normal';
    end

    fprintf('%-4d %-6s %9.4f %11.4f %11.3f %12.3f %11.3f %12.3f  %-14s\n', ...
            bus_data(m, 1), type_names{bus_type(m) + 1}, abs(V(m)), angle(V(m)) * (180 / pi), ...
            P_gen_final(m) * S_base, Q_gen_final(m) * S_base, ...
            P_load(m) * S_base, Q_load(m) * S_base, status_str);
end

% --- Branch Flow & Loss Table ---
fprintf('\n--- LINE FLOWS AND TRANSMISSION LOSSES ---\n');
fprintf('%-5s %-5s %11s %12s %11s %12s %11s %12s\n', ...
        'From', 'To', 'P_ij (MW)', 'Q_ij (MVAR)', 'P_ji (MW)', 'Q_ji (MVAR)', ...
        'P_loss (MW)', 'Q_loss(MVAR)');
fprintf('%s\n', repmat('-', 1, 86));

for l = 1:n_lines
    fprintf('%-5d %-5d %11.3f %12.3f %11.3f %12.3f %11.4f %12.4f\n', ...
            line_data(l, 1), line_data(l, 2), ...
            real(S_from(l)) * S_base, imag(S_from(l)) * S_base, ...
            real(S_to(l))   * S_base, imag(S_to(l))   * S_base, ...
            real(S_loss(l)) * S_base, imag(S_loss(l)) * S_base);
end

% --- System Power Balance Summary ---
P_gen_tot   = sum(P_gen_final) * S_base;
Q_gen_tot   = sum(Q_gen_final) * S_base;
P_load_tot  = sum(P_load)      * S_base;
Q_load_tot  = sum(Q_load)      * S_base;
Q_shunt_tot = Q_shunt_inj_pu   * S_base;
P_loss_tot  = sum(real(S_loss)) * S_base;
Q_loss_tot  = sum(imag(S_loss)) * S_base;

fprintf('\n--- SYSTEM SUMMARY ---\n');
fprintf('Total Generation      : %10.3f MW,  %10.3f MVAR\n', P_gen_tot, Q_gen_tot);
fprintf('Nodal Shunt Injection : %10.3f MW,  %10.3f MVAR\n', 0.0, Q_shunt_tot);
fprintf('Total Load            : %10.3f MW,  %10.3f MVAR\n', P_load_tot, Q_load_tot);
fprintf('Total Line Losses     : %10.4f MW,  %10.4f MVAR\n', P_loss_tot, Q_loss_tot);
fprintf('========================================================================================\n');

%% 5. Plot Convergence Profile
figure('Name', 'Gauss-Seidel Convergence', 'Color', 'w');
semilogy(1:length(err_history), err_history, '-o', 'LineWidth', 1.5, 'MarkerSize', 4);
grid on;
xlabel('Iteration Number');
ylabel('Max Voltage Mismatch |\Delta V| (p.u.)');
title(sprintf('Gauss-Seidel Convergence Profile (\\alpha = %.2f, tol = %.1e)', alpha, tol));
