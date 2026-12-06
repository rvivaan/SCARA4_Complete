classdef s4_serial < handle
%S4_SERIAL  Serial helper for the SCARA4 MAX32690 firmware console.
%   Opens the console UART configured in s4_capture_config(), sends line
%   commands, and waits for replies starting with "OK" or "ERR".

    properties
        Port
        Baud
        Sp
        Timeout
    end

    methods
        function obj = s4_serial(cfg)
            if nargin < 1 || isempty(cfg), cfg = s4_capture_config(); end
            if startsWith(cfg.port, 'TODO')
                error('s4_serial:port', 'Set cfg.port in tools/capture/s4_capture_config.m first.');
            end
            obj.Port = cfg.port;
            obj.Baud = cfg.baud;
            obj.Timeout = cfg.timeout_s;
            obj.Sp = serialport(obj.Port, obj.Baud, 'Timeout', obj.Timeout);
            configureTerminator(obj.Sp, 'LF');
            flush(obj.Sp);
        end

        function [ok, reply] = send(obj, cmd)
            writeline(obj.Sp, strtrim(cmd));
            t0 = tic;
            while toc(t0) < obj.Timeout
                line = strtrim(char(readline(obj.Sp)));
                if isempty(line), continue; end
                if startsWith(line, 'OK')
                    ok = true; reply = line; return
                elseif startsWith(line, 'ERR')
                    ok = false; reply = line; return
                end
            end
            error('s4_serial:timeout', 'Timed out waiting for OK/ERR to "%s".', cmd);
        end

        function [qDegMm, raw] = getPose(obj)
            [ok, raw] = obj.send('POSE');
            if ~ok, error('s4_serial:pose', 'POSE failed: %s', raw); end
            vals = sscanf(strrep(raw, 'OK', ''), '%f,%f,%f,%f');
            if numel(vals) ~= 4
                error('s4_serial:parse', 'Could not parse POSE reply: %s', raw);
            end
            qDegMm = vals(:)';
        end

        function waitIdle(obj, maxWait_s)
            if nargin < 2, maxWait_s = 30; end
            t0 = tic;
            while toc(t0) < maxWait_s
                [ok, line] = obj.send('STATUS');
                if ok && contains(line, 'idle') && ~contains(line, 'homing')
                    return
                end
                pause(0.05);
            end
            error('s4_serial:idleTimeout', 'Robot did not become idle within %.1f s.', maxWait_s);
        end

        function delete(obj)
            if ~isempty(obj.Sp) && isvalid(obj.Sp)
                delete(obj.Sp);
            end
        end
    end
end
