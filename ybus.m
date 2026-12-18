function Y_bus = ybus(line_data, bus_shunt)
% YBUS Constructs the N x N Bus Admittance Matrix (Y_bus) for an AC power
% network using the nominal pi-model for transmission lines and nodal shunts.
%
% Inputs:
%   line_data : [From, To, R, X, B_total] (N_lines x 5, in p.u.)
%   bus_shunt : [Bus_No, B_shunt] (N_shunts x 2, in p.u.), or [] if none
%
% Output:
%   Y_bus     : Complex N_buses x N_buses bus admittance matrix (p.u.)

    n_lines = size(line_data, 1);
    n_buses = max(max(line_data(:, 1:2)));
    Y_bus   = zeros(n_buses, n_buses);

    % Assemble series admittances and half-line charging susceptances
    for l = 1:n_lines
        fb = line_data(l, 1);
        tb = line_data(l, 2);
        z_series     = complex(line_data(l, 3), line_data(l, 4));
        y_series     = 1 / z_series;
        y_half_shunt = 1j * line_data(l, 5) / 2;

        Y_bus(fb, fb) = Y_bus(fb, fb) + y_series + y_half_shunt;
        Y_bus(tb, tb) = Y_bus(tb, tb) + y_series + y_half_shunt;
        Y_bus(fb, tb) = Y_bus(fb, tb) - y_series;
        Y_bus(tb, fb) = Y_bus(tb, fb) - y_series;
    end

    % Add nodal shunt susceptances (capacitive > 0, inductive < 0)
    if ~isempty(bus_shunt)
        for k = 1:size(bus_shunt, 1)
            b_idx = bus_shunt(k, 1);
            Y_bus(b_idx, b_idx) = Y_bus(b_idx, b_idx) + 1j * bus_shunt(k, 2);
        end
    end
end
