function prbs_serial_logger
% prbs_serial_logger.m
% writes each line the ESP32 sends over the serial port during the PRBS open loop test to a new
% CSV file next to this one, as soon as it arrives, and echoes it to the command window. Ctrl+C
% stops it.
%
% - the file is named after the start time, prbs_response_<yyyy-MM-ddTHH-mm-ss>.csv: the date
%   and the 'T' of ISO 8601, with '-' in place of the ':' Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header,
%   and the test (preheat, then PRBS) starts over along with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file

PORT      = 'COM3';
BAUD_RATE = 115200;

started  = datetime('now');
here     = fileparts(mfilename('fullpath'));
csv_file = fullfile(here, ['prbs_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss') '.csv']);

% 'a' flushes after every write ('A' would not), so the file on disk keeps up with the port; and
% two starts within the same second append to one file instead of overwriting it
[file, msg] = fopen(csv_file, 'a');
if file < 0
    error('prbs_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

port = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

% on the board, RTS drives EN and DTR drives GPIO0. A pulse on RTS alone reboots the chip into the
% firmware, as esptool does after an upload, and leaves both lines deasserted, the idle state that
% keeps it running
setDTR(port, false);   % GPIO0 high: boot the firmware, not the download mode
setRTS(port, true);    % EN low: chip held in reset
pause(0.1);
flush(port, 'input');  % the bytes that arrived before the reset
setRTS(port, false);   % EN high: chip boots

fprintf(file, '# logger: %s, %s at %d baud\n', char(started, 'yyyy-MM-dd HH:mm:ss'), PORT, BAUD_RATE);
fprintf('logging %s into %s; Ctrl+C stops\n', PORT, csv_file);

while true
    % '' also when Timeout (10 s) runs out before a whole line, since readline then returns []
    rx_line = char(readline(port));
    rx_line = regexprep(rx_line, '[^\x20-\x7E]', '');  % CR, and any noise a reset leaves on the line
    if isempty(rx_line)
        continue
    end

    % lines that start with '#' and CSV rows, made of letters, digits and _ . , - alone, go in as
    % they are. Anything else, like the firmware's late reads warning, the boot ROM's lines after a
    % reset or a panic dump, goes in as a comment, so the file still parses and the event stays on
    % record
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    fprintf(file, '%s\n', rx_line);
    fprintf('%s\n', rx_line);
end
end
