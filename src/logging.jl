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

# Keep diagnostic reads optional for solvers/platforms without these attributes.
function optional_metric(f)
    try
        return f()
    catch err
        err isa InterruptException && rethrow()
        return missing
    end
end

diagnostics_enabled() = get(ENV, "MES_BENDERS_DIAGNOSTICS", "1") != "0"

function rss_mib()
    Sys.islinux() || return missing
    return open("/proc/self/status") do io
        for line in eachline(io)
            startswith(line, "VmRSS:") && return parse(Int, split(line)[2]) / 1024
        end
        return missing
    end
end

solver_memory(opt) = (;)
with_solver_output(f, opt) = f()

function log_solve(m, context, event; result=(;))
    memory = solver_memory(unsafe_backend(m))
    fields = (; timestamp=now(), node=gethostname(), worker=myid(), pid=getpid(),
              context..., event, rss_MiB=optional_metric(rss_mib), memory..., result...)
    @info "Benders solve $fields"
    flush(stdout)
    flush(stderr)
end

function diagnostic_solve!(m, stage; iteration=nothing, subproblem=nothing,
                           batch=nothing, verbose=false, diagnostics=true)
    diagnostics || return optimize!(m)
    context = (; iteration, stage, subproblem, batch)
    log_solve(m, context, :start)
    started = time()
    try
        if verbose
            with_solver_output(() -> optimize!(m), unsafe_backend(m))
        else
            optimize!(m)
        end
    catch
        log_solve(m, context, :exception)
        rethrow()
    end
    result = (termination=termination_status(m), primal=primal_status(m),
              dual=dual_status(m), raw=optional_metric(() -> raw_status(m)),
              results=result_count(m), seconds=tidy_timing(time() - started))
    log_solve(m, context, :end; result)
    return nothing
end
