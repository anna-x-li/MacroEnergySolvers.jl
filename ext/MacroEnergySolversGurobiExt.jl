module MacroEnergySolversGurobiExt

import MacroEnergySolvers as MES
import Gurobi
import JuMP

function MES.solver_memory(opt::Gurobi.Optimizer)
    # Both attributes are environment-wide. Older Gurobi versions lack them.
    read_gb(name) = MES.optional_metric(() -> JuMP.MOI.get(opt, Gurobi.ModelAttribute(name)))
    return (gurobi_GB=read_gb("MemUsed"), gurobi_peak_GB=read_gb("MaxMemUsed"))
end

function MES.with_solver_output(f, opt::Gurobi.Optimizer)
    silent = JuMP.MOI.get(opt, JuMP.MOI.Silent())
    output = JuMP.MOI.RawOptimizerAttribute("OutputFlag")
    console = JuMP.MOI.RawOptimizerAttribute("LogToConsole")
    old_output = JuMP.MOI.get(opt, output)
    old_console = JuMP.MOI.get(opt, console)
    try
        JuMP.MOI.set(opt, JuMP.MOI.Silent(), false)
        JuMP.MOI.set(opt, console, 1)
        return f()
    finally
        JuMP.MOI.set(opt, console, old_console)
        JuMP.MOI.set(opt, JuMP.MOI.Silent(), silent)
        JuMP.MOI.set(opt, output, old_output)
    end
end

end
