function tee(fid, fmt, varargin)
%TEE Print formatted text to the Command Window and to an open file.
%   uav.tee(fid, fmt, ...) works like fprintf(fmt, ...) and also writes the
%   same text to fid (skip the file by passing fid = []).
fprintf(fmt, varargin{:});
if ~isempty(fid) && fid > 0
    fprintf(fid, fmt, varargin{:});
end
end
