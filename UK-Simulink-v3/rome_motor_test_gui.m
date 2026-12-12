function rome_motor_test_gui()
% ROME_MOTOR_TEST_GUI Standalone bench-testing suite for ROME Arm (J1-J6)
% and Ground Vehicle (W1-W4). Bypasses prerun_check and arm_park_record.

    %% 1. Load Lab Settings (Limits, Signs, Offsets, Max RPM)
    here = fileparts(mfilename('fullpath'));
    cfg = loadLabConfig(here);

    %% 2. Shared Application State
    S = struct();
    S.ESP32_IP          = "192.168.4.1";
    S.ESP32_Port        = 3333;
    S.SSID              = "ROME_ESP32";
    S.client            = [];
    S.connected         = false;
    S.calibrating       = false;
    S.frameMode         = 'firmware';          % 'firmware' or 'model'
    S.overrideLimits    = false;

    % Arm state
    S.selectedJoint     = 1;
    S.armStateStr       = "DISCONNECTED";
    S.armCalibrated     = false;
    S.armDegFW          = NaN(1, 6);           % Firmware degrees
    S.j4EstFW           = 0.0;                 % Open-loop J4 estimate (FW deg)
    S.limitStates       = zeros(1, 6);         % 1 = Pressed, 0 = Clear
    S.limitDataValid    = false;
    S.armTargetFW       = NaN(1, 6);           % Active calibrated target
    S.armStreaming      = false;
    S.jogKeepaliveUntil = 0;                   % Keep Teensy watchdog fed during JOG
    S.waypointsFW       = NaN(3, 6);           % 3 session waypoint slots (FW deg)

    % Ground Vehicle state
    S.selectedWheels    = [true false false false];
    S.gvArmed           = false;
    S.gvActualRPM       = zeros(1, 4);
    S.gvCmdRPM          = zeros(1, 4);
    S.gvTargetMag       = 15.0;
    S.gvLatchDir        = 0;                   % -1, 0, +1
    S.gvHoldDir         = 0;                   % -1, 0, +1

    % Telemetry heartbeat tracking
    S.lastArmRx         = [];
    S.lastGvRx          = [];
    S.armRxCount        = 0;
    S.gvRxCount         = 0;
    S.armHz             = 0;
    S.gvHz              = 0;
    S.hzTimer           = tic;
    S.lastTxTime        = tic;
    S.rxRemainder       = "";

    % Separate Log Window handles
    S.logFig            = [];
    S.logTeensy         = [];
    S.logMega           = [];
    S.logEsp            = [];
    S.bufTeensy         = strings(0, 1);
    S.bufMega           = strings(0, 1);
    S.bufEsp            = strings(0, 1);
    S.MAX_LOG_LINES     = 150;

    %% 3. Build Main UI
    fig = uifigure('Name', 'ROME Bench Motor Test Suite', ...
                   'Position', [100, 80, 1020, 680], ...
                   'Color', [0.12 0.12 0.14], ...
                   'CloseRequestFcn', @onCloseRequest, ...
                   'WindowKeyPressFcn', @onKeyPress, ...
                   'WindowButtonDownFcn', @onMouseDown, ...
                   'WindowButtonUpFcn', @onMouseUp);

    rootGrid = uigridlayout(fig, [2, 1]);
    rootGrid.RowHeight = {56, '1x'};
    rootGrid.Padding = [8 8 8 8];
    rootGrid.RowSpacing = 8;

    % --- PERSISTENT TOP BAR ---
    topPanel = uipanel(rootGrid, 'BackgroundColor', [0.17 0.17 0.20], 'BorderType', 'none');
    topGrid = uigridlayout(topPanel, [1, 8]);
    topGrid.ColumnWidth = {145, 135, 135, '1x', 135, 95, 42, 120};
    topGrid.Padding = [8 8 8 8];

    lblStatus = uilabel(topGrid, 'Text', 'DISCONNECTED', ...
        'FontWeight', 'bold', 'FontSize', 13, 'HorizontalAlignment', 'center', ...
        'FontColor', 'white', 'BackgroundColor', [0.55 0.15 0.15]);

    lblArmHb = uilabel(topGrid, 'Text', 'Arm: -- Hz (stale)', ...
        'FontColor', [0.85 0.85 0.85], 'FontSize', 11, 'HorizontalAlignment', 'center');

    lblGvHb = uilabel(topGrid, 'Text', 'GV: -- Hz (stale)', ...
        'FontColor', [0.85 0.85 0.85], 'FontSize', 11, 'HorizontalAlignment', 'center');

    uilabel(topGrid, 'Text', ''); % Spacer

    btnReconnect = uibutton(topGrid, 'Text', 'Reconnect (Wi-Fi)', ...
        'BackgroundColor', [0.22 0.42 0.65], 'FontColor', 'white', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @(~,~) reconnectHardware(true));

    btnLogs = uibutton(topGrid, 'Text', 'Open Logs', ...
        'BackgroundColor', [0.28 0.28 0.32], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) openLogWindow());

    btnKeys = uibutton(topGrid, 'Text', '?', ...
        'BackgroundColor', [0.28 0.28 0.32], 'FontColor', 'white', 'FontWeight', 'bold', ...
        'Tooltip', sprintf(['Keyboard Shortcuts:\n' ...
                            '  1-6 : Select Joint (Arm) / Toggle Wheel 1-4 (GV)\n' ...
                            '  Left / Right (or - / +) : Relative Jog (Arm)\n' ...
                            '  Space / Esc : Immediate STOP_ALL']), ...
        'ButtonPushedFcn', @(~,~) showKeybindsDialog());

    btnStopAll = uibutton(topGrid, 'Text', 'STOP ALL', ...
        'BackgroundColor', [0.82 0.12 0.12], 'FontColor', 'white', ...
        'FontWeight', 'bold', 'FontSize', 14, ...
        'ButtonPushedFcn', @(~,~) sendStopAll());

    % --- TAB GROUP ---
    tabGroup = uitabgroup(rootGrid);
    tabArm   = uitab(tabGroup, 'Title', 'Arm (J1 - J6)', 'BackgroundColor', [0.14 0.14 0.16]);
    tabGV    = uitab(tabGroup, 'Title', 'Ground Vehicle (W1 - W4)', 'BackgroundColor', [0.14 0.14 0.16]);

    %% 4. TAB 1: ARM UI
    armGrid = uigridlayout(tabArm, [2, 2]);
    armGrid.RowHeight    = {'1x', 82};
    armGrid.ColumnWidth  = {185, '1x'};
    armGrid.Padding      = [8 8 8 8];

    % Left: Joint Selector & Frame/Override Controls
    pArmLeft = uipanel(armGrid, 'Title', 'Joint Selector', 'ForegroundColor', 'white', ...
                       'BackgroundColor', [0.18 0.18 0.21], 'FontWeight', 'bold');
    pArmLeft.Layout.Row = 1; pArmLeft.Layout.Column = 1;
    gArmLeft = uigridlayout(pArmLeft, [9, 1]);
    gArmLeft.RowHeight = {34, 34, 34, 34, 34, 34, '1x', 30, 28};

    btnJoints = gobjects(1, 6);
    for j = 1:6
        txt = sprintf('Joint %d', j);
        if j == 4, txt = 'Joint 4 (No Enc)'; end
        btnJoints(j) = uibutton(gArmLeft, 'state', 'Text', txt, ...
            'Value', (j == 1), 'FontWeight', 'bold', ...
            'ValueChangedFcn', @(src,~) selectJoint(j, src));
    end

    uilabel(gArmLeft, 'Text', ''); % Spacer

    ddFrame = uidropdown(gArmLeft, 'Items', {'Firmware Deg', 'Model Deg'}, ...
        'ItemsData', {'firmware', 'model'}, 'Value', 'firmware', ...
        'ValueChangedFcn', @(src,~) onFrameChanged(src.Value));

    cbOverride = uicheckbox(gArmLeft, 'Text', 'Soft-Limit Override', ...
        'FontColor', [1.0 0.72 0.3], 'Value', false, ...
        'ValueChangedFcn', @(src,~) onOverrideToggle(src));

    % Center: Selected Joint Telemetry & Motion Controls
    pArmMain = uipanel(armGrid, 'Title', 'Selected Joint Control', 'ForegroundColor', 'white', ...
                       'BackgroundColor', [0.18 0.18 0.21], 'FontWeight', 'bold');
    pArmMain.Layout.Row = 1; pArmMain.Layout.Column = 2;
    gArmMain = uigridlayout(pArmMain, [5, 1]);
    gArmMain.RowHeight = {92, 110, 82, 74, '1x'};
    gArmMain.RowSpacing = 8;

    % Row 1: Telemetry & Limit Switch Lamp
    pArmTel = uipanel(gArmMain, 'BackgroundColor', [0.14 0.14 0.16], 'BorderType', 'none');
    gArmTel = uigridlayout(pArmTel, [2, 4]);
    gArmTel.ColumnWidth = {'1.2x', '1x', 130, 175};
    gArmTel.RowHeight   = {22, '1x'};

    lblEncTitle = uilabel(gArmTel, 'Text', 'Joint 1 Position (Firmware Deg)', ...
        'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');
    uilabel(gArmTel, 'Text', 'Joint Limits (Min / Max)', 'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');
    uilabel(gArmTel, 'Text', 'Limit Switch', 'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    lblJ4Title = uilabel(gArmTel, 'Text', 'J4 Est. Override (FW)', 'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');

    lblEncVal = uilabel(gArmTel, 'Text', 'NaN', 'FontSize', 26, 'FontWeight', 'bold', 'FontColor', [0.4 0.9 1.0]);
    lblLimits = uilabel(gArmTel, 'Text', '[-180.0, 160.0] deg', 'FontSize', 14, 'FontColor', 'white');

    pLampWrap = uigridlayout(gArmTel, [1, 2]);
    pLampWrap.ColumnWidth = {36, '1x'}; pLampWrap.Padding = [4 4 4 4];
    lampSel = uilamp(pLampWrap, 'Color', [0.35 0 0]); % Red = Clear, Green = Pressed
    lblLampSel = uilabel(pLampWrap, 'Text', 'CLEAR', 'FontColor', [0.9 0.4 0.4], 'FontWeight', 'bold');

    gJ4Set = uigridlayout(gArmTel, [1, 2]);
    gJ4Set.ColumnWidth = {'1x', 60}; gJ4Set.Padding = [0 6 0 6];
    efJ4Set = uieditfield(gJ4Set, 'numeric', 'Value', 0, 'Enable', 'off');
    btnJ4Set = uibutton(gJ4Set, 'Text', 'Set', 'Enable', 'off', ...
        'ButtonPushedFcn', @(~,~) onSetJ4Est());

    % Row 2: Relative Stepping
    pRel = uipanel(gArmMain, 'Title', 'Relative Jogging (Works Calibrated & Uncalibrated)', ...
                   'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gRel = uigridlayout(pRel, [2, 5]);
    gRel.ColumnWidth = {115, 70, 70, 70, '1x'};
    gRel.RowHeight   = {30, 38};

    uilabel(gRel, 'Text', 'Step Size (deg):', 'FontColor', 'white', 'HorizontalAlignment', 'right');
    efStep = uieditfield(gRel, 'numeric', 'Value', 5.0, 'Limits', [0.1 180], 'ValueDisplayFormat', '%.2f');
    uibutton(gRel, 'Text', '1°',  'ButtonPushedFcn', @(~,~) setStepPreset(1));
    uibutton(gRel, 'Text', '5°',  'ButtonPushedFcn', @(~,~) setStepPreset(5));
    uibutton(gRel, 'Text', '10°', 'ButtonPushedFcn', @(~,~) setStepPreset(10));

    gJogBtns = uigridlayout(gRel, [1, 2]);
    gJogBtns.Layout.Row = 2; gJogBtns.Layout.Column = [1 5];
    gJogBtns.Padding = [0 0 0 0];
    btnJogNeg = uibutton(gJogBtns, 'Text', '◄  - Step', 'FontSize', 14, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22 0.35 0.50], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) jogSelectedJoint(-1));
    btnJogPos = uibutton(gJogBtns, 'Text', '+ Step  ►', 'FontSize', 14, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22 0.35 0.50], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) jogSelectedJoint(+1));

    % Row 3: Absolute Move & Calibration/Park
    pAbs = uipanel(gArmMain, 'Title', 'Absolute Move & Calibration', ...
                   'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gAbs = uigridlayout(pAbs, [1, 6]);
    gAbs.ColumnWidth = {105, 95, 85, '1x', 115, 115};

    uilabel(gAbs, 'Text', 'Target (deg):', 'FontColor', 'white', 'HorizontalAlignment', 'right');
    efAbsTarget = uieditfield(gAbs, 'numeric', 'Value', 0.0, 'Enable', 'off');
    btnAbsGo = uibutton(gAbs, 'Text', 'Go', 'FontWeight', 'bold', 'Enable', 'off', ...
        'BackgroundColor', [0.20 0.52 0.30], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) commandAbsoluteSelected());
    uilabel(gAbs, 'Text', '');
    btnPark = uibutton(gAbs, 'Text', 'Go to Park', 'FontWeight', 'bold', 'Enable', 'off', ...
        'BackgroundColor', [0.30 0.42 0.58], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) commandGoToPark());
    btnCalibrate = uibutton(gAbs, 'Text', 'Calibrate Arm', 'FontWeight', 'bold', ...
        'BackgroundColor', [0.68 0.42 0.12], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) runCalibrationInGui());

    % Row 4: 3 Session Waypoint Slots
    pWp = uipanel(gArmMain, 'Title', 'Session Waypoints (Calibrated Only)', ...
                  'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gWp = uigridlayout(pWp, [1, 6]);
    btnWpStore = gobjects(1, 3);
    btnWpGo    = gobjects(1, 3);
    for w = 1:3
        btnWpStore(w) = uibutton(gWp, 'Text', sprintf('Store W%d', w), 'Enable', 'off', ...
            'ButtonPushedFcn', @(~,~) storeWaypoint(w));
        btnWpGo(w) = uibutton(gWp, 'Text', sprintf('Go W%d', w), 'Enable', 'off', ...
            'BackgroundColor', [0.24 0.44 0.32], 'FontColor', 'white', ...
            'ButtonPushedFcn', @(~,~) goWaypoint(w));
    end

    % Bottom Bar: Inline All-Joints Readout + Copy + Mini Limit Switch Strip
    pArmBot = uipanel(armGrid, 'BackgroundColor', [0.17 0.17 0.20], 'BorderType', 'none');
    pArmBot.Layout.Row = 2; pArmBot.Layout.Column = [1 2];
    gArmBot = uigridlayout(pArmBot, [2, 3]);
    gArmBot.ColumnWidth = {140, '1x', 110};
    gArmBot.RowHeight   = {32, 30};
    gArmBot.Padding     = [8 6 8 6];

    uilabel(gArmBot, 'Text', 'All Joints [J1..J6]:', 'FontColor', 'white', 'FontWeight', 'bold');
    efAllJoints = uieditfield(gArmBot, 'text', 'Value', '[NaN, NaN, NaN, NaN, NaN, NaN]', ...
        'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 12);
    btnCopyArm = uibutton(gArmBot, 'Text', 'Copy', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @(~,~) copyToClipboard(efAllJoints.Value, btnCopyArm));

    uilabel(gArmBot, 'Text', 'Limit Switches:', 'FontColor', [0.78 0.78 0.82], 'FontSize', 11);
    gMiniLim = uigridlayout(gArmBot, [1, 12]);
    gMiniLim.Layout.Row = 2; gMiniLim.Layout.Column = [2 3];
    gMiniLim.Padding = [0 2 0 2];
    gMiniLim.ColumnWidth = repmat({18, 42}, 1, 6);
    miniLamps = gobjects(1, 6);
    for j = 1:6
        miniLamps(j) = uilamp(gMiniLim, 'Color', [0.3 0 0]);
        uilabel(gMiniLim, 'Text', sprintf('J%d', j), 'FontColor', [0.8 0.8 0.85], 'FontSize', 11);
    end

    %% 5. TAB 2: GROUND VEHICLE UI
    gvGrid = uigridlayout(tabGV, [2, 2]);
    gvGrid.RowHeight   = {'1x', 54};
    gvGrid.ColumnWidth = {185, '1x'};
    gvGrid.Padding     = [8 8 8 8];

    % Left: Multi-Select Wheel Selector
    pGvLeft = uipanel(gvGrid, 'Title', 'Wheel Selector (Multi)', 'ForegroundColor', 'white', ...
                      'BackgroundColor', [0.18 0.18 0.21], 'FontWeight', 'bold');
    pGvLeft.Layout.Row = 1; pGvLeft.Layout.Column = 1;
    gGvLeft = uigridlayout(pGvLeft, [7, 1]);
    gGvLeft.RowHeight = {38, 38, 38, 38, '1x', 32, 32};

    btnWheels = gobjects(1, 4);
    for w = 1:4
        btnWheels(w) = uibutton(gGvLeft, 'state', 'Text', sprintf('Wheel %d', w), ...
            'Value', S.selectedWheels(w), 'FontWeight', 'bold', ...
            'ValueChangedFcn', @(src,~) toggleWheel(w, src.Value));
    end
    uilabel(gGvLeft, 'Text', '');
    uibutton(gGvLeft, 'Text', 'Select All', 'ButtonPushedFcn', @(~,~) setAllWheels(true));
    uibutton(gGvLeft, 'Text', 'Clear Selection', 'ButtonPushedFcn', @(~,~) setAllWheels(false));

    % Center: GV Control & Telemetry
    pGvMain = uipanel(gvGrid, 'Title', 'Ground Vehicle Control', 'ForegroundColor', 'white', ...
                      'BackgroundColor', [0.18 0.18 0.21], 'FontWeight', 'bold');
    pGvMain.Layout.Row = 1; pGvMain.Layout.Column = 2;
    gGvMain = uigridlayout(pGvMain, [4, 1]);
    gGvMain.RowHeight = {92, 92, 95, 95};
    gGvMain.RowSpacing = 8;

    % Row 1: GV Status, Arming, Selected RPM Readout
    pGvTel = uipanel(gGvMain, 'BackgroundColor', [0.14 0.14 0.16], 'BorderType', 'none');
    gGvTel = uigridlayout(pGvTel, [2, 3]);
    gGvTel.ColumnWidth = {'1.4x', '1x', 150};
    gGvTel.RowHeight   = {22, '1x'};

    uilabel(gGvTel, 'Text', 'Selected Wheel(s) Actual RPM (Pulse-Only)', ...
        'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');
    uilabel(gGvTel, 'Text', 'Mega Arm / Watchdog', 'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');
    uilabel(gGvTel, 'Text', 'Handshake', 'FontColor', [0.75 0.75 0.8], 'FontWeight', 'bold');

    lblGvSelRpm = uilabel(gGvTel, 'Text', 'W1: 0.0 RPM', 'FontSize', 22, 'FontWeight', 'bold', 'FontColor', [0.4 0.9 1.0]);
    lblGvArmPill = uilabel(gGvTel, 'Text', 'DISARMED', 'FontWeight', 'bold', 'HorizontalAlignment', 'center', ...
        'FontColor', 'white', 'BackgroundColor', [0.45 0.25 0.15]);
    btnStartGv = uibutton(gGvTel, 'Text', 'Arm GV (START_GV)', 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22 0.50 0.30], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) sendStartGv());

    % Row 2: Target RPM & Presets
    pRpm = uipanel(gGvMain, 'Title', sprintf('Target Speed (Cap: %.0f RPM from lab_settings.m)', cfg.max_rpm), ...
                   'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gRpm = uigridlayout(pRpm, [1, 6]);
    gRpm.ColumnWidth = {115, 95, 75, 75, 75, '1x'};

    uilabel(gRpm, 'Text', 'Target RPM:', 'FontColor', 'white', 'HorizontalAlignment', 'right');
    efRpm = uieditfield(gRpm, 'numeric', 'Value', 15.0, 'Limits', [0 120], 'ValueDisplayFormat', '%.1f', ...
        'ValueChangedFcn', @(src,~) onTargetRpmChanged(src));
    uibutton(gRpm, 'Text', '10 RPM', 'ButtonPushedFcn', @(~,~) setRpmPreset(10));
    uibutton(gRpm, 'Text', '25 RPM', 'ButtonPushedFcn', @(~,~) setRpmPreset(25));
    uibutton(gRpm, 'Text', '50 RPM', 'ButtonPushedFcn', @(~,~) setRpmPreset(50));
    uilabel(gRpm, 'Text', '');

    % Row 3: Momentary (Hold-to-Spin)
    pHold = uipanel(gGvMain, 'Title', 'Momentary Control (Hold Mouse Button Down to Spin)', ...
                    'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gHold = uigridlayout(pHold, [1, 2]);
    btnHoldNeg = uibutton(gHold, 'Text', 'HOLD:  - Reverse', 'FontSize', 14, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22 0.35 0.50], 'FontColor', 'white');
    btnHoldPos = uibutton(gHold, 'Text', 'HOLD:  + Forward', 'FontSize', 14, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22 0.35 0.50], 'FontColor', 'white');

    % Row 4: Latched (Run Until Turned Off)
    pLatch = uipanel(gGvMain, 'Title', 'Latched Control (Runs Until Stopped)', ...
                     'ForegroundColor', [0.85 0.85 0.9], 'BackgroundColor', [0.15 0.15 0.18]);
    gLatch = uigridlayout(pLatch, [1, 3]);
    btnLatchNeg = uibutton(gLatch, 'Text', 'LATCH:  - Reverse', 'FontSize', 13, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.25 0.42 0.45], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) setGvLatch(-1));
    btnLatchPos = uibutton(gLatch, 'Text', 'LATCH:  + Forward', 'FontSize', 13, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.25 0.42 0.45], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) setGvLatch(+1));
    btnStopWheels = uibutton(gLatch, 'Text', 'Stop Wheels (0 RPM)', 'FontSize', 13, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.65 0.20 0.20], 'FontColor', 'white', ...
        'ButtonPushedFcn', @(~,~) stopWheelsOnly());

    % Bottom Bar: All-Wheels Inline Readout + Copy
    pGvBot = uipanel(gvGrid, 'BackgroundColor', [0.17 0.17 0.20], 'BorderType', 'none');
    pGvBot.Layout.Row = 2; pGvBot.Layout.Column = [1 2];
    gGvBot = uigridlayout(pGvBot, [1, 3]);
    gGvBot.ColumnWidth = {155, '1x', 110};
    gGvBot.Padding     = [8 8 8 8];

    uilabel(gGvBot, 'Text', 'All Wheels [W1..W4]:', 'FontColor', 'white', 'FontWeight', 'bold');
    efAllWheels = uieditfield(gGvBot, 'text', 'Value', '[0.0, 0.0, 0.0, 0.0]', ...
        'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 12);
    btnCopyGv = uibutton(gGvBot, 'Text', 'Copy', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @(~,~) copyToClipboard(efAllWheels.Value, btnCopyGv));

    %% 6. Polling & Keepalive Timer (20 Hz)
    pollTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.05, ...
                      'BusyMode', 'drop', 'TimerFcn', @onTimerTick);

    allGrids = findall(fig, 'Type', 'uigridlayout');
    for g = 1:numel(allGrids)
        if isprop(allGrids(g).Parent, 'BackgroundColor')
            allGrids(g).BackgroundColor = allGrids(g).Parent.BackgroundColor;
        end
    end

    updateArmUi();
    updateGvUi();
    reconnectHardware(false);
    start(pollTimer);

    %% ====================================================================
    %  NETWORKING & TELEMETRY LOOP
    %  ====================================================================
    function reconnectHardware(tryWifi)
        if S.calibrating, return; end
        closeSocket();

        if tryWifi && ispc
            lblStatus.Text = 'WIFI CONNECT...';
            lblStatus.BackgroundColor = [0.6 0.45 0.1];
            drawnow;
            appendLog('esp', sprintf('[SYS] Running: netsh wlan connect name="%s"', S.SSID));
            [st, out] = system(sprintf('netsh wlan connect name="%s"', S.SSID));
            appendLog('esp', sprintf('[WIFI] exit=%d: %s', st, strtrim(out)));
            pause(2.0);
        end

        lblStatus.Text = 'CONNECTING...';
        lblStatus.BackgroundColor = [0.6 0.45 0.1];
        drawnow;

        try
            S.client = tcpclient(S.ESP32_IP, S.ESP32_Port, 'ConnectTimeout', 4);
            pause(0.3);
            flush(S.client);
            S.connected = true;
            S.armStateStr = "CONNECTED";
            appendLog('esp', sprintf('[SYS] Connected to %s:%d', S.ESP32_IP, S.ESP32_Port));
            sendRaw("STATUS");
        catch ME
            S.connected = false;
            S.armStateStr = "DISCONNECTED";
            appendLog('esp', sprintf('[ERR] Connect failed: %s', ME.message));
        end
        updateTopBar();
    end

    function closeSocket()
        S.connected = false;
        S.gvArmed = false;
        S.armStreaming = false;
        if ~isempty(S.client)
            try clear S.client; catch, end
            S.client = [];
        end
    end

    function sendRaw(lineStr)
        if ~S.connected || isempty(S.client), return; end
        try
            write(S.client, uint8(char(string(lineStr) + newline)));
            appendLog('esp', "[TX] " + string(lineStr));
        catch ME
            appendLog('esp', "[TX ERR] " + ME.message);
            S.connected = false;
        end
    end

    function onTimerTick(~, ~)
        if ~isvalid(fig), return; end
        if S.calibrating, return; end

        % 1. Drain incoming telemetry
        if S.connected && ~isempty(S.client)
            try
                avail = S.client.NumBytesAvailable;
                if avail > 0
                    raw = char(read(S.client, avail, 'char'));
                    fullStr = S.rxRemainder + string(raw);
                    parts = splitlines(fullStr);
                    if endsWith(fullStr, newline)
                        S.rxRemainder = "";
                    else
                        S.rxRemainder = parts(end);
                        parts(end) = [];
                    end
                    for k = 1:numel(parts)
                        ln = strtrim(parts(k));
                        if strlength(ln) > 0
                            parseTelemetryLine(ln);
                        end
                    end
                end
            catch ME
                appendLog('esp', "[RX ERR] " + ME.message);
                S.connected = false;
            end
        end

        % 2. Stream keepalive / active commands (~10 Hz)
        if S.connected && toc(S.lastTxTime) >= 0.09
            S.lastTxTime = tic;
            gvDir = S.gvHoldDir;
            if gvDir == 0, gvDir = S.gvLatchDir; end

            if gvDir ~= 0
                S.gvCmdRPM = zeros(1, 4);
                S.gvCmdRPM(S.selectedWheels) = gvDir * S.gvTargetMag;
            else
                S.gvCmdRPM = zeros(1, 4);
            end

            if S.armCalibrated && S.armStreaming && ~any(isnan(S.armTargetFW))
                msg = sprintf('ROME,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f', ...
                    S.gvCmdRPM(1), S.gvCmdRPM(2), S.gvCmdRPM(3), S.gvCmdRPM(4), ...
                    S.armTargetFW(1), S.armTargetFW(2), S.armTargetFW(3), ...
                    S.armTargetFW(4), S.armTargetFW(5), S.armTargetFW(6));
                sendRaw(msg);
            elseif S.gvArmed && gvDir ~= 0
                msg = sprintf('%.2f,%.2f,%.2f,%.2f', S.gvCmdRPM);
                sendRaw(msg);
            elseif now*86400 < S.jogKeepaliveUntil
                sendRaw("STATUS");
            end
        end

        % 3. Update Hz counters once per second
        if toc(S.hzTimer) >= 1.0
            dt = toc(S.hzTimer);
            S.armHz = S.armRxCount / dt;
            S.gvHz  = S.gvRxCount / dt;
            S.armRxCount = 0;
            S.gvRxCount  = 0;
            S.hzTimer = tic;
        end

        % 4. Refresh UI
        updateTopBar();
        updateArmUi();
        updateGvUi();
    end

    function parseTelemetryLine(ln)
        if startsWith(ln, "ARM,")
            S.lastArmRx = tic;
            S.armRxCount = S.armRxCount + 1;
            appendLog('teensy', ln);
            toks = split(ln, ",");
            if numel(toks) >= 8
                ang = str2double(toks(2:7)).';
                st  = strtrim(toks(8));
                S.armStateStr = st;
                S.armCalibrated = strcmpi(st, "READY");
                if S.armCalibrated
                    S.armDegFW = ang;
                    S.armDegFW(4) = S.j4EstFW;
                    if any(isnan(S.armTargetFW))
                        S.armTargetFW = S.armDegFW;
                    end
                else
                    S.armDegFW = NaN(1, 6);
                end
                % Optional 6 trailing limit switch fields (patched Teensy)
                if numel(toks) >= 14
                    S.limitStates = str2double(toks(9:14)).';
                    S.limitDataValid = true;
                end
            end
        elseif startsWith(ln, "LIMITS,")
            S.lastArmRx = tic;
            S.armRxCount = S.armRxCount + 1;
            appendLog('teensy', ln);
            toks = split(ln, ",");
            if numel(toks) >= 7
                S.limitStates = str2double(toks(2:7)).';
                S.limitDataValid = true;
            end
        elseif startsWith(ln, "GV,")
            S.lastGvRx = tic;
            S.gvRxCount = S.gvRxCount + 1;
            appendLog('mega', ln);
            toks = split(ln, ",");
            if numel(toks) >= 5
                S.gvActualRPM = str2double(toks(2:5)).';
            end
        elseif contains(ln, "ARM_READY")
            S.lastArmRx = tic;
            S.armCalibrated = true;
            S.armStateStr = "READY";
            appendLog('teensy', ln);
        else
            appendLog('esp', "[RX] " + ln);
        end
    end

    %% ====================================================================
    %  ARM ACTIONS
    %  ====================================================================
    function selectJoint(j, src)
        S.selectedJoint = j;
        for k = 1:6
            btnJoints(k).Value = (k == j);
        end
        if isvalid(src), src.Value = true; end
        updateArmUi();
    end

    function setStepPreset(val)
        efStep.Value = val;
    end

    function onFrameChanged(newFrame)
        S.frameMode = newFrame;
        updateArmUi();
    end

    function onOverrideToggle(src)
        if src.Value
            answ = uiconfirm(fig, ...
                ['Enabling Soft-Limit Override bypasses lab_settings.m joint limits ' ...
                 'and the GV max_rpm cap. Continue?'], ...
                'Confirm Soft-Limit Override', ...
                'Options', {'Enable Override', 'Cancel'}, 'DefaultOption', 2, 'Icon', 'warning');
            if strcmp(answ, 'Enable Override')
                S.overrideLimits = true;
            else
                src.Value = false;
                S.overrideLimits = false;
            end
        else
            S.overrideLimits = false;
        end
        updateArmUi();
    end

    function onSetJ4Est()
        S.j4EstFW = efJ4Set.Value;
        if S.armCalibrated
            S.armDegFW(4) = S.j4EstFW;
            S.armTargetFW(4) = S.j4EstFW;
        end
        updateArmUi();
    end

    function jogSelectedJoint(dirSign)
        if ~S.connected || S.calibrating, return; end
        j = S.selectedJoint;
        stepDisp = dirSign * abs(efStep.Value);

        % Convert step sign to firmware degrees
        if strcmp(S.frameMode, 'model')
            deltaFW = stepDisp * cfg.arm_sign(j);
        else
            deltaFW = stepDisp;
        end

        % Block moving deeper into a pressed limit switch; allow backoff
        if S.limitDataValid && S.limitStates(j) == 1
            awaySign = sign(cfg.arm_fw_other(j) - cfg.arm_fw_switch(j));
            if sign(deltaFW) ~= awaySign
                uialert(fig, sprintf('Joint %d limit switch is PRESSED. Only backoff direction is allowed.', j), ...
                    'Limit Switch Active', 'Icon', 'warning');
                return;
            end
        end

        if S.armCalibrated
            basePos = S.armTargetFW;
            if any(isnan(basePos)), basePos = S.armDegFW; end
            if any(isnan(basePos)), return; end
            newTarget = basePos(j) + deltaFW;
            if ~S.overrideLimits
                [lo, hi] = getFwBounds(j);
                newTarget = min(max(newTarget, lo), hi);
            end
            S.armTargetFW = basePos;
            S.armTargetFW(j) = newTarget;
            if j == 4, S.j4EstFW = newTarget; end
            S.armStreaming = true;
        else
            % Uncalibrated relative jog: JOG,<0-indexed joint>,<delta_deg>
            % Note: Teensy JOG multiplies delta by toward = sign(other - switch)
            toward = sign(cfg.arm_fw_other(j) - cfg.arm_fw_switch(j));
            teensyDelta = deltaFW * toward;
            sendRaw(sprintf('JOG,%d,%.3f', j - 1, teensyDelta));
            S.jogKeepaliveUntil = now*86400 + max(1.5, abs(deltaFW)/15.0);
            if j == 4, S.j4EstFW = S.j4EstFW + deltaFW; end
        end
    end

    function commandAbsoluteSelected()
        if ~S.connected || ~S.armCalibrated || S.calibrating, return; end
        j = S.selectedJoint;
        valDisp = efAbsTarget.Value;
        if strcmp(S.frameMode, 'model')
            valFW = cfg.arm_sign(j) * valDisp + cfg.arm_offset_deg(j);
        else
            valFW = valDisp;
        end
        if ~S.overrideLimits
            [lo, hi] = getFwBounds(j);
            if valFW < lo || valFW > hi
                uialert(fig, sprintf('Target %.1f° (FW) is outside [%.1f, %.1f]. Enable Override to bypass.', ...
                    valFW, lo, hi), 'Out of Range', 'Icon', 'warning');
                return;
            end
        end
        if any(isnan(S.armTargetFW)), S.armTargetFW = S.armDegFW; end
        S.armTargetFW(j) = valFW;
        if j == 4, S.j4EstFW = valFW; end
        S.armStreaming = true;
    end

    function commandGoToPark()
        if ~S.connected || ~S.armCalibrated || S.calibrating, return; end
        S.armTargetFW = cfg.homePosFW;
        S.j4EstFW = cfg.homePosFW(4);
        S.armStreaming = true;
        appendLog('esp', '[SYS] Commanding Park posture.');
    end

    function storeWaypoint(idx)
        if ~S.armCalibrated || any(isnan(S.armDegFW)), return; end
        S.waypointsFW(idx, :) = S.armDegFW;
        btnWpGo(idx).Tooltip = mat2str(round(S.armDegFW, 1));
        updateArmUi();
    end

    function goWaypoint(idx)
        if ~S.connected || ~S.armCalibrated || any(isnan(S.waypointsFW(idx, :))), return; end
        S.armTargetFW = S.waypointsFW(idx, :);
        S.j4EstFW = S.armTargetFW(4);
        S.armStreaming = true;
    end

    function runCalibrationInGui()
        if ~S.connected || S.calibrating, return; end
        answ = uiconfirm(fig, ...
            'Clear the arm zone and keep a hand on power cut-off. Start CAL_ARM?', ...
            'Confirm Calibration', 'Options', {'Start Calibration', 'Cancel'}, ...
            'DefaultOption', 2, 'Icon', 'warning');
        if ~strcmp(answ, 'Start Calibration'), return; end

        S.calibrating = true;
        S.calAborted  = false;
        S.armStreaming = false;
        S.armStateStr = "CALIBRATING";
        lblStatus.Text = 'CALIBRATING...';
        lblStatus.BackgroundColor = [0.75 0.45 0.10];
        drawnow;

        homeCmd = sprintf('HOME,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f', cfg.homePosFW);
        sendRaw(homeCmd);
        pause(0.2);
        sendRaw("CAL_ARM");

        t0 = tic;
        gotReady = false;
        while isvalid(fig) && ~S.calAborted && toc(t0) < 120
            if S.connected && ~isempty(S.client) && S.client.NumBytesAvailable > 0
                raw = strtrim(readline(S.client));
                appendLog('teensy', raw);
                if contains(raw, "ARM_READY")
                    gotReady = true;
                    break;
                elseif contains(raw, "CAL_ABORTED")
                    S.calAborted = true;
                    break;
                end
            end
            drawnow;
            pause(0.03);
        end

        S.calibrating = false;
        if S.calAborted
            S.armCalibrated = false;
            S.armStateStr = "UNCALIBRATED";
            appendLog('esp', '[SYS] Calibration aborted by STOP_ALL.');
        elseif gotReady
            S.armCalibrated = true;
            S.armStateStr = "READY";
            S.j4EstFW = cfg.homePosFW(4);
            S.armTargetFW = cfg.homePosFW;
            S.armStreaming = true;
            appendLog('esp', '[SYS] Calibration complete. J4 estimate reset.');
        else
            uialert(fig, 'Calibration timed out (120 s) without ARM_READY.', 'Calibration Timeout');
        end
        updateTopBar();
        updateArmUi();
    end

    %% ====================================================================
    %  GROUND VEHICLE ACTIONS
    %  ====================================================================
    function toggleWheel(w, val)
        S.selectedWheels(w) = logical(val);
        updateGvUi();
    end

    function setAllWheels(val)
        S.selectedWheels(:) = logical(val);
        for w = 1:4, btnWheels(w).Value = val; end
        updateGvUi();
    end

    function onTargetRpmChanged(src)
        cap = cfg.max_rpm;
        if S.overrideLimits, cap = 120; end
        if src.Value > cap
            src.Value = cap;
        end
        S.gvTargetMag = src.Value;
    end

    function setRpmPreset(val)
        cap = cfg.max_rpm;
        if S.overrideLimits, cap = 120; end
        efRpm.Value = min(val, cap);
        S.gvTargetMag = efRpm.Value;
    end

    function sendStartGv()
        if ~S.connected, return; end
        sendRaw("START_GV");
        S.gvArmed = true;
        updateGvUi();
    end

    function setGvLatch(dirSign)
        if ~S.connected, return; end
        if ~S.gvArmed, sendStartGv(); end
        S.gvLatchDir = dirSign;
        updateGvUi();
    end

    function stopWheelsOnly()
        S.gvLatchDir = 0;
        S.gvHoldDir = 0;
        S.gvCmdRPM = zeros(1, 4);
        if S.connected
            sendRaw("0.0,0.0,0.0,0.0");
        end
        updateGvUi();
    end

    function onMouseDown(~, ~)
        if ~isvalid(fig) || ~S.connected, return; end
        obj = fig.CurrentObject;
        if isequal(obj, btnHoldNeg)
            if ~S.gvArmed, sendStartGv(); end
            S.gvHoldDir = -1;
        elseif isequal(obj, btnHoldPos)
            if ~S.gvArmed, sendStartGv(); end
            S.gvHoldDir = +1;
        end
    end

    function onMouseUp(~, ~)
        if S.gvHoldDir ~= 0
            S.gvHoldDir = 0;
            if S.gvLatchDir == 0 && S.connected
                S.gvCmdRPM = zeros(1, 4);
                sendRaw("0.0,0.0,0.0,0.0");
            end
        end
    end

    %% ====================================================================
    %  GLOBAL SAFETY, KEYBINDS, LOGS & CLEANUP
    %  ====================================================================
    function sendStopAll()
        S.calAborted = true;
        S.gvLatchDir = 0;
        S.gvHoldDir = 0;
        S.gvArmed = false;
        S.armStreaming = false;
        S.jogKeepaliveUntil = 0;
        S.gvCmdRPM = zeros(1, 4);
        if S.connected
            sendRaw("STOP_ALL");
        end
        appendLog('esp', '[SYS] STOP_ALL issued.');
        updateTopBar();
        updateGvUi();
    end

    function onKeyPress(~, evt)
        if isa(fig.CurrentObject, 'matlab.ui.control.NumericEditField') || ...
           isa(fig.CurrentObject, 'matlab.ui.control.EditField')
            return; % Don't hijack typing in numeric boxes
        end
        switch evt.Key
            case {'space', 'escape'}
                sendStopAll();
            case {'1','2','3','4','5','6'}
                n = str2double(evt.Key);
                if tabGroup.SelectedTab == tabArm
                    selectJoint(n, btnJoints(n));
                elseif n <= 4
                    newVal = ~S.selectedWheels(n);
                    btnWheels(n).Value = newVal;
                    toggleWheel(n, newVal);
                end
            case {'leftarrow', 'subtract', 'hyphen'}
                if tabGroup.SelectedTab == tabArm, jogSelectedJoint(-1); end
            case {'rightarrow', 'add', 'equal'}
                if tabGroup.SelectedTab == tabArm, jogSelectedJoint(+1); end
        end
    end

    function showKeybindsDialog()
        msg = sprintf([ ...
            'Global:\n' ...
            '  Space / Esc        : Immediate STOP_ALL\n\n' ...
            'Arm Tab:\n' ...
            '  1 - 6              : Select Joint J1 - J6\n' ...
            '  Left / -           : Relative Jog (- Step)\n' ...
            '  Right / +          : Relative Jog (+ Step)\n\n' ...
            'Ground Vehicle Tab:\n' ...
            '  1 - 4              : Toggle Wheel W1 - W4']);
        uialert(fig, msg, 'Keyboard Shortcuts', 'Icon', 'info');
    end

    function openLogWindow()
        if ~isempty(S.logFig) && isvalid(S.logFig)
            figure(S.logFig);
            return;
        end
        S.logFig = uifigure('Name', 'ROME Raw Telemetry & TX/RX Logs', ...
                            'Position', [150, 120, 960, 420], 'Color', [0.12 0.12 0.14]);
        lg = uigridlayout(S.logFig, [2, 3], 'BackgroundColor', [0.12 0.12 0.14]);
        lg.RowHeight = {24, '1x'};
        uilabel(lg, 'Text', 'Teensy (Arm)', 'FontColor', 'white', 'FontWeight', 'bold');
        uilabel(lg, 'Text', 'Mega (Ground Vehicle)', 'FontColor', 'white', 'FontWeight', 'bold');
        uilabel(lg, 'Text', 'ESP32 / Raw TX-RX', 'FontColor', 'white', 'FontWeight', 'bold');

        S.logTeensy = uitextarea(lg, 'Editable', 'off', 'FontName', 'Consolas', ...
            'Value', safeLogCell(S.bufTeensy));
        S.logMega   = uitextarea(lg, 'Editable', 'off', 'FontName', 'Consolas', ...
            'Value', safeLogCell(S.bufMega));
        S.logEsp    = uitextarea(lg, 'Editable', 'off', 'FontName', 'Consolas', ...
            'Value', safeLogCell(S.bufEsp));
    end

    function c = safeLogCell(strBuf)
        if isempty(strBuf)
            c = {''};
        else
            c = cellstr(flipud(strBuf(:))); % Newest lines at top
        end
    end

    function appendLog(which, lineStr)
        ts = datestr(now, 'HH:MM:SS.FFF');
        entry = sprintf('[%s] %s', ts, string(lineStr));
        switch which
            case 'teensy'
                S.bufTeensy(end+1, 1) = entry;
                if numel(S.bufTeensy) > S.MAX_LOG_LINES, S.bufTeensy(1) = []; end
                if ~isempty(S.logTeensy) && isvalid(S.logTeensy)
                    S.logTeensy.Value = safeLogCell(S.bufTeensy);
                end
            case 'mega'
                S.bufMega(end+1, 1) = entry;
                if numel(S.bufMega) > S.MAX_LOG_LINES, S.bufMega(1) = []; end
                if ~isempty(S.logMega) && isvalid(S.logMega)
                    S.logMega.Value = safeLogCell(S.bufMega);
                end
            otherwise
                S.bufEsp(end+1, 1) = entry;
                if numel(S.bufEsp) > S.MAX_LOG_LINES, S.bufEsp(1) = []; end
                if ~isempty(S.logEsp) && isvalid(S.logEsp)
                    S.logEsp.Value = safeLogCell(S.bufEsp);
                end
        end
    end

    function copyToClipboard(strVal, btnHandle)
        clipboard('copy', strVal);
        orig = btnHandle.Text;
        btnHandle.Text = 'Copied!';
        t = timer('StartDelay', 1.0, 'TimerFcn', @(~,~) restoreBtnText(btnHandle, orig));
        start(t);
    end

    function restoreBtnText(btnHandle, orig)
        if isvalid(btnHandle), btnHandle.Text = orig; end
    end

    function onCloseRequest(~, ~)
        try stop(pollTimer); delete(pollTimer); catch, end
        try sendStopAll(); pause(0.05); catch, end
        closeSocket();
        if ~isempty(S.logFig) && isvalid(S.logFig), delete(S.logFig); end
        delete(fig);
    end

    %% ====================================================================
    %  UI REFRESH & CONVERSION HELPERS
    %  ====================================================================
    function updateTopBar()
        if ~S.connected
            lblStatus.Text = 'DISCONNECTED';
            lblStatus.BackgroundColor = [0.55 0.15 0.15];
        elseif S.calibrating
            lblStatus.Text = 'CALIBRATING';
            lblStatus.BackgroundColor = [0.75 0.45 0.10];
        elseif S.armCalibrated
            lblStatus.Text = 'READY (CAL)';
            lblStatus.BackgroundColor = [0.16 0.52 0.24];
        else
            lblStatus.Text = upper(char(S.armStateStr));
            lblStatus.BackgroundColor = [0.55 0.42 0.12];
        end

        % Arm heartbeat
        if isempty(S.lastArmRx) || toc(S.lastArmRx) > 1.0
            lblArmHb.Text = 'Arm: STALE';
            lblArmHb.FontColor = [0.95 0.45 0.45];
        else
            lblArmHb.Text = sprintf('Arm: %.0f Hz', S.armHz);
            lblArmHb.FontColor = [0.45 0.95 0.55];
        end

        % GV heartbeat
        if isempty(S.lastGvRx) || toc(S.lastGvRx) > 1.0
            lblGvHb.Text = 'GV: STALE';
            lblGvHb.FontColor = [0.95 0.45 0.45];
        else
            lblGvHb.Text = sprintf('GV: %.0f Hz', S.gvHz);
            lblGvHb.FontColor = [0.45 0.95 0.55];
        end
    end

    function updateArmUi()
        j = S.selectedJoint;
        frameLbl = 'Firmware Deg';
        if strcmp(S.frameMode, 'model'), frameLbl = 'Model Deg'; end

        if j == 4
            lblEncTitle.Text = sprintf('Joint 4 (Open-Loop / Est, %s)', frameLbl);
            efJ4Set.Enable = 'on'; btnJ4Set.Enable = 'on';
            lblJ4Title.FontColor = [1.0 0.85 0.4];
        else
            lblEncTitle.Text = sprintf('Joint %d Position (%s)', j, frameLbl);
            efJ4Set.Enable = 'off'; btnJ4Set.Enable = 'off';
            lblJ4Title.FontColor = [0.5 0.5 0.55];
        end

        % Convert positions to active frame
        dispPos = fwToDisplay(S.armDegFW);
        if isnan(dispPos(j))
            lblEncVal.Text = 'NaN';
        else
            lblEncVal.Text = sprintf('%.2f°', dispPos(j));
        end

        % Min/Max limits in active frame
        [loFW, hiFW] = getFwBounds(j);
        bDisp = sort(fwToDisplayScalar(j, [loFW, hiFW]));
        lblLimits.Text = sprintf('[%.1f, %.1f] deg', bDisp(1), bDisp(2));

        % Limit switch lamps (Green = Pressed, Red = Clear)
        for k = 1:6
            if S.limitStates(k) == 1
                miniLamps(k).Color = [0 1 0];
            else
                miniLamps(k).Color = [0.35 0 0];
            end
        end
        if S.limitStates(j) == 1
            lampSel.Color = [0 1 0];
            lblLampSel.Text = 'PRESSED';
            lblLampSel.FontColor = [0.3 1.0 0.3];
        else
            lampSel.Color = [0.35 0 0];
            lblLampSel.Text = 'CLEAR';
            lblLampSel.FontColor = [0.9 0.4 0.4];
        end

        % Enable/disable calibrated-only controls
        calEn = 'off';
        if S.connected && S.armCalibrated && ~S.calibrating, calEn = 'on'; end
        efAbsTarget.Enable = calEn;
        btnAbsGo.Enable    = calEn;
        btnPark.Enable     = calEn;
        for w = 1:3
            btnWpStore(w).Enable = calEn;
            if strcmp(calEn, 'on') && ~any(isnan(S.waypointsFW(w, :)))
                btnWpGo(w).Enable = 'on';
            else
                btnWpGo(w).Enable = 'off';
            end
        end

        % Inline all-joints readout
        parts = strings(1, 6);
        for k = 1:6
            if isnan(dispPos(k))
                parts(k) = "NaN";
            else
                parts(k) = sprintf('%.2f', dispPos(k));
            end
        end
        efAllJoints.Value = char("[" + join(parts, ", ") + "]");
    end

    function updateGvUi()
        sel = find(S.selectedWheels);
        if isempty(sel)
            lblGvSelRpm.Text = 'None Selected';
        elseif numel(sel) == 1
            lblGvSelRpm.Text = sprintf('W%d: %.1f RPM', sel, S.gvActualRPM(sel));
        else
            items = arrayfun(@(w) sprintf('W%d:%.1f', w, S.gvActualRPM(w)), sel, 'UniformOutput', false);
            lblGvSelRpm.Text = strjoin(items, '  ');
        end

        if S.gvArmed
            if S.gvHoldDir ~= 0 || S.gvLatchDir ~= 0
                lblGvArmPill.Text = 'ACTIVE (STREAMING)';
                lblGvArmPill.BackgroundColor = [0.16 0.52 0.24];
            else
                lblGvArmPill.Text = 'ARMED (IDLE)';
                lblGvArmPill.BackgroundColor = [0.22 0.42 0.65];
            end
        else
            lblGvArmPill.Text = 'DISARMED';
            lblGvArmPill.BackgroundColor = [0.45 0.25 0.15];
        end

        efAllWheels.Value = sprintf('[%.1f, %.1f, %.1f, %.1f]', S.gvActualRPM);
    end

    function [lo, hi] = getFwBounds(j)
        a = cfg.arm_fw_switch(j);
        b = cfg.arm_fw_other(j);
        lo = min(a, b) + cfg.arm_fw_margin_deg;
        hi = max(a, b) - cfg.arm_fw_margin_deg;
    end

    function out = fwToDisplay(fwVec)
        if strcmp(S.frameMode, 'model')
            out = (fwVec - cfg.arm_offset_deg) ./ cfg.arm_sign;
        else
            out = fwVec;
        end
    end

    function out = fwToDisplayScalar(j, fwVals)
        if strcmp(S.frameMode, 'model')
            out = (fwVals - cfg.arm_offset_deg(j)) ./ cfg.arm_sign(j);
        else
            out = fwVals;
        end
    end
end

%% ========================================================================
%  CONFIG LOADER (Reads lab_settings.m safely without modifying workspace)
%  ========================================================================
function cfg = loadLabConfig(here)
    % Defaults matching lab_settings.m in case run outside folder
    cfg.arm_sign          = [1 -1 -1 1 1 1];
    cfg.arm_offset_deg    = [0 180 90 0 0 0];
    cfg.arm_fw_switch     = [-180 132 141 -165 90 180];
    cfg.arm_fw_other      = [ 160   0   1  165 -90 -170];
    cfg.arm_fw_margin_deg = 2.0;
    cfg.max_rpm           = 80;
    cfg.homePosFW         = [0, 90, 90, 1, 0, 0];

    lsFile = fullfile(here, 'lab_settings.m');
    if isfile(lsFile)
        try
            run(lsFile);
            if exist('arm_sign', 'var'),          cfg.arm_sign = arm_sign(:).'; end
            if exist('arm_offset_deg', 'var'),    cfg.arm_offset_deg = arm_offset_deg(:).'; end
            if exist('arm_fw_switch', 'var'),     cfg.arm_fw_switch = arm_fw_switch(:).'; end
            if exist('arm_fw_other', 'var'),      cfg.arm_fw_other = arm_fw_other(:).'; end
            if exist('arm_fw_margin_deg', 'var'), cfg.arm_fw_margin_deg = arm_fw_margin_deg; end
            if exist('max_rpm', 'var'),           cfg.max_rpm = max_rpm; end
        catch ME
            warning('rome_motor_test_gui:labSettings', 'Could not load lab_settings.m: %s', ME.message);
        end
    end
end