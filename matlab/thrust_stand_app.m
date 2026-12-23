function thrust_stand_app(port)
% THRUST_STAND_APP  Static thrust test stand with two ways to control the throttle:
%   - MATLAB mode:     type a throttle % in the box
%   - Controller mode: use your RC transmitter
% Either way: live current, battery voltage, RPM and THRUST graphs, a results
% table (with grams per watt), load cell tare/calibration, and Save CSV.
%
%   thrust_stand_app("COM5")      % Windows
%   thrust_stand_app              % auto-detects the port (Mac)
%
%   The Pico must be running thrust_stand_pico.ino. Quit the Arduino IDE first.
%
%   Controls:
%     - Mode buttons: MATLAB control / Controller
%     - Throttle box (MATLAB mode): type a % and press Enter (ramps 10% per second)
%     - STOP button or SPACEBAR = immediate stop (in Controller mode the stick
%       must go back to the bottom before the motor runs again)
%     - Record point = average the last AVG_S seconds into a table row
%       (MATLAB mode also records automatically at each steady throttle)
%     - Zero current (motor stopped), Save CSV
%     - Tare load cell (motor stopped, nothing on the load cell)
%     - Calibrate: tare, put a known weight on, type its grams, click Calibrate
%     - Close the window = motor stops, Pico goes back to Controller mode,
%       data is saved automatically.

maxPct    = 100;     % lower (e.g. 50) to cap the MATLAB throttle during first tests
SETTLE_S  = 2.0;     % MATLAB mode: wait this long at a steady throttle before measuring
AVG_S     = 2.0;     % average over this long
windowSec = 30;      % seconds visible on the live graphs
lowPackV  = 14.0;    % 4S stop level (3.5 V per cell)
baud      = 115200;

% ---------- find and open the port ----------
if nargin < 1 || isempty(port)
    ports = serialportlist("available");
    pick  = ports(contains(ports, "usbmodem") | contains(ports, "usbserial") | ...
                  startsWith(ports, "COM"));
    if isempty(pick)
        error("No Pico found. Plug it in and quit the Arduino IDE.");
    end
    port = pick(end);
end

s = serialport(port, baud);
configureTerminator(s, "LF");
setDTR(s, true);
s.Timeout = 0.5;
cleanupObj = onCleanup(@() shutdownPico(s));   % stop, back to controller mode, release port
fprintf("Connected to %s\n", port);
pause(1);
flush(s);

% ---------- state ----------
matlabMode  = false;
targetPct   = 0;
running     = true;
steadyStart = NaN;
recordedFor = -1;
lcCalibrated = [];          % unknown until the first data line
tblData = zeros(0, 7);      % Throttle, Current, Volts, Power, RPM, Thrust, g/W
logT    = zeros(0,1);
logMode = logT;
logPct  = logT;
logI    = logT;
logV    = logT;
logP    = logT;
logR    = logT;
logF    = logT;             % thrust (g)
logMv   = logT;             % load cell (mV, change since tare)

% ---------- black window ----------
bg     = [0 0 0];
axBg   = [0.08 0.08 0.08];
fg     = [0.92 0.92 0.92];
gridC  = [0.45 0.45 0.45];
orange = [1.00 0.55 0.20];
blue   = [0.30 0.70 1.00];
purple = [0.85 0.45 1.00];
green  = [0.35 0.90 0.45];
onCol  = [0.20 0.35 0.65];
offCol = [0.20 0.20 0.20];

fig = figure("Name", "Static Thrust Stand: MATLAB or Controller", "NumberTitle", "off", ...
             "Color", bg, "Units", "normalized", "OuterPosition", [0.04 0.04 0.92 0.92], ...
             "CloseRequestFcn", @onClose, "WindowKeyPressFcn", @onKey);

% four graphs, stacked on the left
axI = makeAxes([0.06 0.775 0.57 0.18]);
ylabel(axI, "Current (A)", "Color", fg);
ttlI = title(axI, "Current", "Color", fg, "FontSize", 12);
hI = animatedline(axI, "Color", orange, "LineWidth", 2);

axV = makeAxes([0.06 0.545 0.57 0.18]);
ylabel(axV, "Battery (V)", "Color", fg);
ttlV = title(axV, "Battery voltage", "Color", fg, "FontSize", 12);
hV = animatedline(axV, "Color", blue, "LineWidth", 2);
yline(axV, lowPackV, "--", "Color", [1 0.35 0.35], "LineWidth", 1);

axR = makeAxes([0.06 0.315 0.57 0.18]);
ylabel(axR, "RPM", "Color", fg);
ttlR = title(axR, "Motor speed", "Color", fg, "FontSize", 12);
hR = animatedline(axR, "Color", purple, "LineWidth", 2);

axF = makeAxes([0.06 0.07 0.57 0.18]);
xlabel(axF, "Time (s)", "Color", fg);
ylF  = ylabel(axF, "Thrust (g)", "Color", fg);
ttlF = title(axF, "Thrust", "Color", fg, "FontSize", 12);
hF = animatedline(axF, "Color", green, "LineWidth", 2);

linkaxes([axI axV axR axF], "x");

% ---------- controls (right side) ----------
btnMatlab = uicontrol(fig, "Style", "pushbutton", "String", "MATLAB control", ...
          "Units", "normalized", "Position", [0.67 0.935 0.15 0.045], "FontWeight", "bold", ...
          "BackgroundColor", offCol, "ForegroundColor", fg, "Callback", @(~,~) setMode(true));
btnCtrl = uicontrol(fig, "Style", "pushbutton", "String", "Controller", ...
          "Units", "normalized", "Position", [0.83 0.935 0.15 0.045], "FontWeight", "bold", ...
          "BackgroundColor", onCol, "ForegroundColor", "w", "Callback", @(~,~) setMode(false));
uicontrol(fig, "Style", "text", "String", "Throttle (%)", "Units", "normalized", ...
          "Position", [0.67 0.88 0.15 0.04], "FontSize", 13, "FontWeight", "bold", ...
          "BackgroundColor", bg, "ForegroundColor", fg);
pctBox = uicontrol(fig, "Style", "edit", "String", "0", "Units", "normalized", ...
          "Position", [0.83 0.875 0.15 0.05], "FontSize", 16, "Enable", "off", ...
          "BackgroundColor", axBg, "ForegroundColor", fg, "Callback", @onEdit);
uicontrol(fig, "Style", "pushbutton", "String", "STOP  (space)", "Units", "normalized", ...
          "Position", [0.67 0.79 0.31 0.075], "FontSize", 17, "FontWeight", "bold", ...
          "BackgroundColor", [0.85 0.15 0.15], "ForegroundColor", "w", ...
          "Callback", @(~,~) stopNow());
uicontrol(fig, "Style", "pushbutton", "String", "Record point", "Units", "normalized", ...
          "Position", [0.67 0.735 0.10 0.045], "BackgroundColor", onCol, ...
          "ForegroundColor", "w", "Callback", @onRecord);
uicontrol(fig, "Style", "pushbutton", "String", "Zero current", "Units", "normalized", ...
          "Position", [0.775 0.735 0.10 0.045], "BackgroundColor", offCol, ...
          "ForegroundColor", fg, "Callback", @(~,~) writeline(s, "Z"));
uicontrol(fig, "Style", "pushbutton", "String", "Save CSV", "Units", "normalized", ...
          "Position", [0.88 0.735 0.10 0.045], "FontWeight", "bold", ...
          "BackgroundColor", [0.15 0.45 0.25], "ForegroundColor", "w", ...
          "Callback", @(~,~) saveCsv(true));

% load cell row: Tare | weight (g) box | Calibrate
uicontrol(fig, "Style", "pushbutton", "String", "Tare load cell", "Units", "normalized", ...
          "Position", [0.67 0.68 0.10 0.045], "BackgroundColor", offCol, ...
          "ForegroundColor", fg, "Callback", @onTare);
calBox = uicontrol(fig, "Style", "edit", "String", "", "Units", "normalized", ...
          "Position", [0.775 0.68 0.10 0.045], "FontSize", 12, ...
          "TooltipString", "Known weight in grams", ...
          "BackgroundColor", axBg, "ForegroundColor", fg);
uicontrol(fig, "Style", "pushbutton", "String", "Calibrate (g)", "Units", "normalized", ...
          "Position", [0.88 0.68 0.10 0.045], "FontWeight", "bold", ...
          "BackgroundColor", [0.45 0.35 0.10], "ForegroundColor", "w", ...
          "Callback", @onCalibrate);

readout = uicontrol(fig, "Style", "text", "String", "Waiting for Pico", ...
          "Units", "normalized", "Position", [0.67 0.45 0.31 0.22], "FontSize", 12, ...
          "HorizontalAlignment", "left", "BackgroundColor", bg, "ForegroundColor", fg);
tbl = uitable(fig, "Data", tblData, ...
          "ColumnName", {'Throttle', 'Current A', 'Volts', 'Power W', 'RPM', 'Thrust g', 'g/W'}, ...
          "Units", "normalized", "Position", [0.67 0.11 0.31 0.33], "FontSize", 10, ...
          "ColumnWidth", {55, 65, 50, 60, 55, 60, 45}, "RowName", []);
status = uicontrol(fig, "Style", "text", "String", "Connected", "Units", "normalized", ...
          "Position", [0.67 0.015 0.31 0.085], "FontSize", 11, ...
          "HorizontalAlignment", "left", "ForegroundColor", [1 0.4 0.4], ...
          "BackgroundColor", bg);

% ---------- main loop ----------
writeline(s, "M0");                 % start in controller mode
t0 = tic;
lastSend = tic;
while running
    % MATLAB mode heartbeat: resend the throttle 5x per second
    if matlabMode && toc(lastSend) >= 0.2
        writeline(s, "T" + string(round(targetPct)));
        lastSend = tic;
    end

    while running && s.NumBytesAvailable > 0
        msg = readline(s);
        if isempty(msg) || strlength(msg) == 0
            continue
        end
        msg = strtrim(msg);

        if startsWith(msg, "D,")
            v = sscanf(char(extractAfter(msg, "D,")), "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f");
            if numel(v) ~= 11
                continue
            end
            handleData(toc(t0), v);
        elseif startsWith(msg, "#")
            status.String = strtrim(extractAfter(msg, "#"));
        else
            status.String = "Unexpected data (wrong sketch on the Pico?): " + msg;
        end
    end

    drawnow limitrate
    pause(0.01);
end

% ---------- shut down and auto-save ----------
try
    writeline(s, "S");
    writeline(s, "M0");
catch
end
if isvalid(fig)
    delete(fig);
end
saveCsv(false);

% ---------- helpers (nested, share the variables above) ----------
    function a = makeAxes(pos)
        a = axes(fig, "Position", pos, "Color", axBg, "XColor", fg, "YColor", fg, ...
                 "GridColor", gridC, "GridAlpha", 0.5, "FontSize", 10);
        grid(a, "on");
        hold(a, "on");
    end

    function handleData(t, v)
        picoMatlab = v(2) > 0.5;
        actPct = v(3);
        amps   = v(4);
        volts  = v(5);
        watts  = v(6);
        rpm    = v(7);
        rxOk   = v(8) > 0.5;
        thrust = v(9);
        lcMv   = v(10);
        flags  = round(v(11));
        isCal  = bitand(flags, 1) > 0;
        isSat  = bitand(flags, 2) > 0;
        noHx   = bitand(flags, 4) > 0;

        % The Pico falls back to controller mode on its own if MATLAB goes quiet
        if matlabMode && ~picoMatlab
            showMode(false);
        end

        % thrust graph shows grams once calibrated, millivolts before that
        if isempty(lcCalibrated) || lcCalibrated ~= isCal
            lcCalibrated = isCal;
            clearpoints(hF);
            if isCal
                ylF.String = "Thrust (g)";
            else
                ylF.String = "Load cell (mV)";
            end
        end

        logT(end+1,1)    = t;
        logMode(end+1,1) = picoMatlab;
        logPct(end+1,1)  = actPct;
        logI(end+1,1)    = amps;
        logV(end+1,1)    = volts;
        logP(end+1,1)    = watts;
        logR(end+1,1)    = rpm;
        if isCal
            logF(end+1,1) = thrust;
        else
            logF(end+1,1) = NaN;
        end
        logMv(end+1,1)   = lcMv;

        addpoints(hI, t, amps);
        addpoints(hV, t, volts);
        addpoints(hR, t, rpm);
        if isCal
            addpoints(hF, t, thrust);
        else
            addpoints(hF, t, lcMv);
        end
        xlim(axI, [max(0, t - windowSec), max(windowSec, t)]);

        ttlI.String = sprintf("Current: %.2f A  at  %.0f %% throttle", amps, actPct);
        ttlV.String = sprintf("Battery: %.2f V  (%.2f V per cell)", volts, volts / 4);
        ttlR.String = sprintf("Motor speed: %.0f RPM", rpm);
        if noHx
            ttlF.String = "Load cell: HX711 NOT FOUND (check DAT/CLK/power)";
            ttlF.Color = [1 0.4 0.4];
        elseif isSat
            ttlF.String = "Load cell: OVERLOAD / out of range";
            ttlF.Color = [1 0.4 0.4];
        elseif isCal
            ttlF.String = sprintf("Thrust: %.0f g  (%.2f N)", thrust, thrust * 9.80665e-3);
            ttlF.Color = fg;
        else
            ttlF.String = sprintf("Load cell: %.4f mV  (NOT calibrated - use Calibrate)", lcMv);
            ttlF.Color = [1 0.8 0.3];
        end

        if picoMatlab
            modeTxt = "MATLAB";
            stateTxt = updateSteady(t, actPct);
        else
            modeTxt = "Controller";
            if rxOk
                stateTxt = "receiver connected";
            else
                stateTxt = "NO receiver signal";
            end
        end
        if isCal
            thrTxt = sprintf("%.0f g", thrust);
            if watts > 1
                effTxt = sprintf("%.2f g/W", thrust / watts);
            else
                effTxt = "-";
            end
        else
            thrTxt = "not calibrated";
            effTxt = "-";
        end
        readout.String = sprintf(['Mode:       %s\nThrottle:   %.0f %%\nCurrent:    %.2f A\n' ...
                                  'Voltage:    %.2f V\nPower:      %.1f W\nRPM:        %.0f\n' ...
                                  'Thrust:     %s\nEfficiency: %s\n%s'], ...
                                 modeTxt, actPct, amps, volts, watts, rpm, thrTxt, effTxt, stateTxt);
    end

    function txt = updateSteady(t, actPct)
        % MATLAB mode: once the throttle has reached the target and held for
        % SETTLE_S, average the next AVG_S seconds into one table row.
        if targetPct <= 0
            resetSteady();
            txt = "type a throttle to start";
            return
        end
        if abs(actPct - targetPct) > 0.5
            resetSteady();
            txt = sprintf("ramping to %d %%", round(targetPct));
            return
        end
        if recordedFor == targetPct
            txt = sprintf("%d %% recorded - type the next throttle", round(targetPct));
            return
        end
        if isnan(steadyStart)
            steadyStart = t;
        end
        elapsed = t - steadyStart;
        if elapsed < SETTLE_S
            txt = sprintf("settling... %.1f s", SETTLE_S - elapsed);
        elseif elapsed < SETTLE_S + AVG_S
            txt = sprintf("measuring... %.1f s", SETTLE_S + AVG_S - elapsed);
        else
            addRow(logT >= steadyStart + SETTLE_S);
            recordedFor = targetPct;
            txt = sprintf("%d %% recorded", round(targetPct));
        end
    end

    function resetSteady()
        steadyStart = NaN;
    end

    function addRow(mask)
        if ~any(mask)
            return
        end
        pct = round(mean(logPct(mask)));
        I   = mean(logI(mask));
        V   = mean(logV(mask));
        P   = mean(logP(mask));
        R   = mean(logR(mask));
        F   = mean(logF(mask));          % NaN if not calibrated
        if P > 1
            eff = F / P;
        else
            eff = NaN;
        end
        tblData(end+1, :) = round([pct, I, V, P, R, F, eff], 2);
        tbl.Data = tblData;
        status.String = sprintf("Recorded %d %%: %.2f A, %.1f W, %.0f g", pct, I, P, F);
    end

    function onRecord(~, ~)
        if isempty(logT)
            status.String = "No data yet";
            return
        end
        addRow(logT >= logT(end) - AVG_S);
    end

    function onTare(~, ~)
        writeline(s, "L");
        status.String = "Taring... keep the stand still";
    end

    function onCalibrate(~, ~)
        g = str2double(calBox.String);
        if isnan(g) || g <= 0
            status.String = "Type the known weight in grams in the box first (e.g. 500)";
            return
        end
        writeline(s, "C" + string(g));
        status.String = "Calibrating... keep the weight still";
    end

    function saveCsv(askUser)
        if isempty(logT)
            if askUser
                status.String = "Nothing to save yet";
            end
            return
        end
        stamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
        defName = "thrust_test_" + stamp + ".csv";
        if askUser
            [f, p] = uiputfile("*.csv", "Save data as", defName);
            if isequal(f, 0)
                return
            end
            fullName = fullfile(p, f);
        else
            fullName = fullfile(pwd, defName);
        end

        raw = table(logT, logMode, logPct, logI, logV, logP, logR, logF, logMv, ...
                    'VariableNames', {'time_s', 'matlab_mode', 'throttle_pct', 'current_A', ...
                                      'voltage_V', 'power_W', 'rpm', 'thrust_g', 'loadcell_mV'});
        writetable(raw, fullName);

        if ~isempty(tblData)
            pts = array2table(tblData, 'VariableNames', {'throttle_pct', 'current_A', ...
                              'voltage_V', 'power_W', 'rpm', 'thrust_g', 'g_per_W'});
            [p2, n2] = fileparts(fullName);
            writetable(pts, fullfile(p2, n2 + "_points.csv"));
        end

        msgTxt = "Saved " + fullName;
        fprintf("%s\n", msgTxt);
        if askUser && isvalid(status)
            status.String = msgTxt;
        end
    end

    function setMode(toMatlab)
        targetPct = 0;
        pctBox.String = "0";
        recordedFor = -1;
        resetSteady();
        if toMatlab
            writeline(s, "M1");
        else
            writeline(s, "M0");
        end
        lastSend = tic;
        showMode(toMatlab);
    end

    function showMode(toMatlab)
        matlabMode = toMatlab;
        if toMatlab
            btnMatlab.BackgroundColor = onCol;
            btnMatlab.ForegroundColor = "w";
            btnCtrl.BackgroundColor = offCol;
            btnCtrl.ForegroundColor = fg;
            pctBox.Enable = "on";
        else
            btnCtrl.BackgroundColor = onCol;
            btnCtrl.ForegroundColor = "w";
            btnMatlab.BackgroundColor = offCol;
            btnMatlab.ForegroundColor = fg;
            pctBox.Enable = "off";
            targetPct = 0;
            pctBox.String = "0";
        end
    end

    function onEdit(src, ~)
        if ~matlabMode
            src.String = "0";
            return
        end
        val = str2double(src.String);
        if isnan(val)
            src.String = string(targetPct);
            return
        end
        targetPct = min(max(round(val), 0), maxPct);
        src.String = string(targetPct);
        recordedFor = -1;
        resetSteady();
    end

    function stopNow()
        targetPct = 0;
        pctBox.String = "0";
        recordedFor = -1;
        resetSteady();
        writeline(s, "S");
    end

    function onKey(~, evt)
        if evt.Key == "space"
            stopNow();
        end
    end

    function onClose(~, ~)
        stopNow();
        running = false;
    end
end

function shutdownPico(s)
% Always try to stop the motor, return to controller mode, and release the port.
try
    writeline(s, "S");
    writeline(s, "M0");
catch
end
try
    delete(s);
catch
end
end
