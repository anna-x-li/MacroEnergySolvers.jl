const DATE_FORMAT = "yyyy-mm-dd HH:MM:SS"

### functions for logging
function log_formatter(level::LogLevel, _module, group, id, file, line)
    (color, _, suffix) = Logging.default_metafmt(level, _module, group, id, file, line)
    return color, "$(Dates.format(now(), DATE_FORMAT))", suffix
end

function set_logger(log_level::LogLevel = Logging.Info)
    logger = ConsoleLogger(stdout, log_level, meta_formatter = log_formatter)
    global_logger(logger)
end

set_logger(logger::AbstractLogger) = global_logger(logger)

# Current process RSS includes native solver allocations. Sys.maxrss() would
# only report the high-water mark, even after a worker releases memory.
function worker_rss_mib()
    Sys.islinux() || return missing
    try
        return open("/proc/self/status") do io
            for line in eachline(io)
                startswith(line, "VmRSS:") || continue
                kib = tryparse(Int, split(line)[2])
                return isnothing(kib) ? missing : round(kib / 1024; digits=1)
            end
            return missing
        end
    catch err
        # Some compute environments restrict access to procfs.
        err isa SystemError || err isa Base.IOError || rethrow()
        return missing
    end
end

function log_subproblem_event(m, stage, event, index, iteration)
    timestamp = Dates.format(now(), dateformat"yyyy-mm-dd HH:MM:SS.sss")
    status = event == :after ?
        " termination=$(termination_status(m)) primal=$(primal_status(m)) dual=$(dual_status(m))" : ""
    @info "$timestamp Benders iteration=$iteration worker=$(myid()) node=$(gethostname()) subproblem=$index stage=$stage event=$event rss_mib=$(worker_rss_mib())$status"
    # An OOM kill can prevent Julia's normal shutdown flush.
    flush(stdout)
    flush(stderr)
    return nothing
end

# Functions to trunc numbers when logging
function get_exponent_sciform(number::Real)
    # Get the exponent of a number in scientific notation
    return number == 0.0 ? 0 : Int(floor(log10(abs(number))))
end
function round_from_tol(n::Real, tol::Real, rshift::Int)
    # Round a number n to the same number of digits as the tolerance (+ shift on the right)
    return round(n, digits = (-1) * get_exponent_sciform(tol) + rshift)
end

# Functions to round / reformat timing records
function tidy_timing(time::Real)
    return round(time, digits = 3)
end
