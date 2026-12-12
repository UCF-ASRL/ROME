function rome_remote_bridge(action)
% ROME_REMOTE_BRIDGE  Non-blocking Java UDP bridge (no toolboxes required).
%   rome_remote_bridge          % start bridge
%   rome_remote_bridge('stop')  % stop bridge

    import java.net.DatagramSocket
    import java.net.InetAddress

    persistent sock

    if nargin < 1, action = 'start'; end

    % Always clean up any existing/orphaned timers and socket
    old = timerfindall('Name', 'ROME_Remote_HTTP_Timer');
    if ~isempty(old), stop(old); delete(old); end
    if ~isempty(sock)
        try sock.close(); catch, end
    end
    sock = [];

    if strcmpi(action, 'stop')
        diary('off');
        fprintf('[ROME Remote] Bridge stopped.\n');
        return;
    end

    modelName = 'ROME_9DOF';
    thisDir   = fileparts(mfilename('fullpath'));
    logFile   = fullfile(thisDir, 'matlab_console.log');

    diary('off');
    if isfile(logFile), delete(logFile); end
    diary(logFile);

    % Built-in Java UDP socket with 1 ms timeout (non-blocking)
    sock = DatagramSocket();
    sock.setSoTimeout(1);
    espAddr = InetAddress.getByName('192.168.4.1');

    tmr = timer( ...
         'Name', 'ROME_Remote_HTTP_Timer', ...
         'ExecutionMode', 'fixedSpacing', ...
         'Period', 0.5, ...
         'TasksToExecute', Inf, ...
         'BusyMode', 'drop', ...
         'ErrorFcn', @(~,e) fprintf('[ROME Remote] Timer error: %s\n', e.Data.message), ...
         'TimerFcn', @(~,~) pollESP32(sock, espAddr, modelName, logFile, ''));

    start(tmr);
    fprintf('[ROME Remote] Non-blocking UDP bridge active -> 192.168.4.1:3335\n');
end

function sendUDP(sock, espAddr, textStr)
    import java.net.DatagramPacket
    bytes = typecast(uint8(textStr), 'int8');
    pkt   = DatagramPacket(bytes, numel(bytes), espAddr, 3335);
    sock.send(pkt);
end

function pollESP32(sock, espAddr, modelName, logFile, busyTask)
    import java.net.DatagramPacket

    % 1. Drain any incoming command from ESP32 immediately (1 ms timeout)
    rxBuf = zeros(1, 256, 'int8');
    while true
        rxPkt = DatagramPacket(rxBuf, numel(rxBuf));
        try
            sock.receive(rxPkt);
            len  = rxPkt.getLength();
            data = rxPkt.getData();
            cmd  = strtrim(char(typecast(data(1:len), 'uint8')'));
            if ~isempty(cmd)
                handleCommand(sock, espAddr, modelName, logFile, cmd);
            end
        catch
            break; % timeout -> no more packets waiting
        end
    end

    % 2. Send compact status packet (fire-and-forget)
    payload = buildStatus(modelName, logFile, busyTask);
    try
        sendUDP(sock, espAddr, jsonencode(payload));
    catch ME
        fprintf('[ROME Remote] UDP send error: %s\n', ME.message);
    end
end

function handleCommand(sock, espAddr, modelName, logFile, cmd)
    fprintf('\n[ROME Remote] Received: %s\n', cmd);
    try
        if strcmp(cmd, 'START')
            if isfolder('Optitrack') && ~contains(path, fullfile(pwd, 'Optitrack'))
                addpath(fullfile(pwd, 'Optitrack'));
            end
            if ~bdIsLoaded(modelName), load_system(modelName); end
            if strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
                set_param(modelName, 'SimulationCommand', 'start');
            end
        elseif strcmp(cmd, 'STOP')
            if bdIsLoaded(modelName)
                set_param(modelName, 'SimulationCommand', 'stop');
            end
        elseif startsWith(cmd, 'MODE:')
            m = str2double(extractAfter(cmd, 'MODE:'));
            if bdIsLoaded(modelName) && ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
                fprintf('[ROME Remote] Stop model before changing mode.\n');
                return;
            end
            evalin('base', sprintf('rome_mode(%d);', m));
        elseif strcmp(cmd, 'CALIBRATE')
            if bdIsLoaded(modelName) && ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
                fprintf('[ROME Remote] Stop model before calibrating.\n');
                return;
            end
            sendUDP(sock, espAddr, jsonencode(buildStatus(modelName, logFile, 'CALIBRATING')));
            evalin('base', 'calibrateROMEArm');
        end
    catch ME
        fprintf('[ROME Remote] Error on %s: %s\n', cmd, ME.message);
    end
end

function s = buildStatus(modelName, logFile, busyTask)
    persistent cachedLog cachedPrerun cachedVerdict
    if isempty(cachedLog),     cachedLog     = '';   end
    if isempty(cachedPrerun),  cachedPrerun  = '--'; end
    if isempty(cachedVerdict), cachedVerdict = '--'; end

    s = struct('sim_status', 'unloaded', 'sim_time', 0, 'run_mode', [], ...
               'busy_task', busyTask, 'prerun', cachedPrerun, ...
               'verdict', cachedVerdict, 'log', cachedLog);

    if evalin('base', 'exist(''run_mode'', ''var'')')
        s.run_mode = evalin('base', 'run_mode');
    end

    isRunning = false;
    if bdIsLoaded(modelName)
        s.sim_status = get_param(modelName, 'SimulationStatus');
        isRunning    = strcmp(s.sim_status, 'running');
        if isRunning
            s.sim_time = get_param(modelName, 'SimulationTime');
        end
    end

    % Skip disk I/O completely while Simulink is running
    if ~isRunning && isfile(logFile)
        fid = fopen(logFile, 'r');
        if fid ~= -1
            fseek(fid, 0, 'eof');
            fsize = ftell(fid);
            fseek(fid, max(0, fsize - 1024), 'bof');
            txt = fread(fid, '*char')';
            fclose(fid);

            lines = splitlines(txt);
            lines = lines(~cellfun('isempty', strtrim(lines)));
            tail  = lines(max(1, end-10):end);
            cachedLog = strjoin(tail, newline);
            if numel(cachedLog) > 600
                cachedLog = cachedLog(end-599:end);
            end
            for k = 1:numel(tail)
                if contains(tail{k}, 'PRERUN CHECK mode'), cachedPrerun  = tail{k}; end
                if contains(tail{k}, 'RUN VERDICT mode'),  cachedVerdict = tail{k}; end
            end
            s.log     = cachedLog;
            s.prerun  = cachedPrerun;
            s.verdict = cachedVerdict;
        end
    end
end