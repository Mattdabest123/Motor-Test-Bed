function battery_live_plot(port)
% BATTERY_LIVE_PLOT  Live chart of battery voltage from Arduino (battery_voltage.ino).
%
%   battery_live_plot                         % auto-detects the Arduino port
%   battery_live_plot("/dev/cu.usbmodem11201") % Mac, or a specific port
%   battery_live_plot("COM3")                 % Windows
%
%   The Arduino must be running battery_voltage.ino, which sends lines like:
%       battery_V:16.35,cell_V:4.088
%
%   Close the Arduino IDE's Serial Monitor/Plotter first.
%   Close the figure window to stop. Data is saved to battery_data.csv.

baud      = 115200;
windowSec = 60;           % seconds of data visible on the chart
lowPackV  = 14.0;         % 4S stop-testing level (3.5 V per cell)

% ---------- find the port ----------
if nargin < 1
    ports = serialportlist("available");
    pick  = ports(contains(ports, "usbmodem") | contains(ports, "usbserial") | ...
                  startsWith(ports, "COM"));
    if isempty(pick)
        error("No Arduino port found. Plug it in, close the Arduino IDE Serial Monitor, " + ...
              "and check serialportlist.");
    end
    port = pick(end);
end

% ---------- connect ----------
s = serialport(port, baud);
configureTerminator(s, "CR/LF");
s.Timeout = 2;
cleanupObj = onCleanup(@() delete(s));   % release the port when done

fprintf("Connected to %s. Waiting for Arduino to start...\n", port);
pause(2);        % Arduino resets when the port opens
flush(s);

% ---------- figure ----------
fig = figure("Name", "Battery Voltage", "NumberTitle", "off", "Color", "w");
ax = axes(fig);
hold(ax, "on"); grid(ax, "on");
xlabel(ax, "Time (s)");
ylabel(ax, "Battery voltage (V)");
title(ax, "Battery voltage (4S LiPo)");

hBatt = animatedline(ax, "Color", [0 0.45 0.74], "LineWidth", 2);
yline(ax, lowPackV, "--r", "Stop testing (14.0 V)", "LineWidth", 1);
ylim(ax, [12 17.5]);
legend(ax, "battery\_V", "Location", "southwest");

valueText = text(ax, 0.98, 0.95, "", "Units", "normalized", ...
                 "HorizontalAlignment", "right", "FontSize", 12, ...
                 "FontWeight", "bold");

% ---------- data storage ----------
tData = zeros(0,1); battData = zeros(0,1); cellData = zeros(0,1);
t0 = tic;

% ---------- main loop ----------
while ishandle(fig)
    if s.NumBytesAvailable == 0
        drawnow limitrate
        continue
    end

    msg = readline(s);
    if isempty(msg)
        continue
    end

    % Strip the "label:" parts, leaving "16.35,4.088" (any warning text after is ignored)
    nums = sscanf(regexprep(char(msg), "[A-Za-z_]+:", ""), "%f,%f");
    if numel(nums) < 2
        continue          % skip startup messages or partial lines
    end

    t = toc(t0);
    tData(end+1,1)    = t;        %#ok<AGROW>
    battData(end+1,1) = nums(1);  %#ok<AGROW>
    cellData(end+1,1) = nums(2);  %#ok<AGROW>

    addpoints(hBatt, t, nums(1));
    xlim(ax, [max(0, t - windowSec), max(windowSec, t)]);
    valueText.String = sprintf("%.2f V  (%.3f V/cell)", nums(1), nums(2));
    if nums(1) < lowPackV && nums(1) > 1
        valueText.Color = [0.85 0.1 0.1];      % red when low
    else
        valueText.Color = [0 0 0];
    end

    drawnow limitrate
end

% ---------- save ----------
if ~isempty(tData)
    T = table(tData, battData, cellData, ...
              'VariableNames', {'time_s', 'battery_V', 'cell_V'});
    writetable(T, "battery_data.csv");
    fprintf("Saved %d samples to battery_data.csv\n", numel(tData));
end
end
