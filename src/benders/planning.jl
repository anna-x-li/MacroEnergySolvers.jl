"""
    solve_planning_problem(m::Model, planning_variables::Vector{String})

Solves the planning (upper-level) problem in the Benders decomposition algorithm.

This function attempts to solve the planning problem and handles potential numerical issues,
particularly with negative capacities, by rounding small values to zero if needed.

# Arguments
- `m::Model`: The JuMP model representing the planning problem
- `planning_variables::Vector{String}`: Names of the variables of the planning problem

Returns the planning solution and lower bound. Log each attempt before changing the
model, and restore solver settings even when a retry fails.
"""
function solve_planning_problem(m::Model, planning_variables::Vector{String};
                                iteration=nothing, diagnostics=true)
    diagnostic_solve!(m, :planning; iteration, diagnostics)
    if !solved_and_feasible(m)
        silent = get_attribute(m, MOI.Silent())
        try
            unset_silent(m)
            diagnostic_solve!(m, :planning_retry; iteration, diagnostics)
            status = termination_status(m)
            if !solved_and_feasible(m) && status == INFEASIBLE
                compute_conflict!(m)
                list_of_conflicting_constraints = ConstraintRef[];
                for (F, S) in list_of_constraint_types(m)
                    for con in all_constraints(m, F, S)
                        if get_attribute(con, MOI.ConstraintConflictStatus()) == MOI.IN_CONFLICT
                            push!(list_of_conflicting_constraints, con)
                        end
                    end
                end
                display(list_of_conflicting_constraints)
                error("The planning solution is infeasible. This should not happen.")
            elseif !solved_and_feasible(m) && status in (INFEASIBLE_OR_UNBOUNDED, NUMERICAL_ERROR) &&
                   occursin("Gurobi", solver_name(m))
                homogeneous = get_attribute(m, "BarHomogeneous")
                focus = get_attribute(m, "NumericFocus")
                try
                    set_attribute(m, "BarHomogeneous", 1)
                    set_attribute(m, "NumericFocus", 3)
                    diagnostic_solve!(m, :planning_numeric_retry; iteration, diagnostics)
                    if !solved_and_feasible(m)
                        write_to_file(m, joinpath(pwd(), "planning.lp"))
                    end
                finally
                    MOI.set(backend(m), MOI.RawOptimizerAttribute("BarHomogeneous"), homogeneous)
                    MOI.set(backend(m), MOI.RawOptimizerAttribute("NumericFocus"), focus)
                end
            end
        finally
            # Restoring via JuMP marks the solved model dirty and hides its solution.
            silent && MOI.set(backend(m), MOI.Silent(), true)
        end
    end
    solved_and_feasible(m) || error("Planning solve failed: $(termination_status(m)), $(primal_status(m))")
    return process_planning_sol(m, planning_variables), objective_value(m)
end

function add_approximate_variable_cost!(m::Model, number_of_subproblems::Int)

    if haskey(m, :vTHETA)
        
        @warn "Variable vTHETA already exists in the model. Skipping addition of approximate variable cost because it has already been added."

        unregister(m, :ePlanningCost)

        @expression(m, ePlanningCost, objective_function(m) - sum(m[:vTHETA]))

        drop_zeros!(m[:ePlanningCost])

        return
    end

    @variable(m, vTHETA[w in 1:number_of_subproblems])

    if haskey(m, :eLowerBoundOperatingCost)
        @constraint(m, cThetaLowerBound[w in 1:number_of_subproblems], vTHETA[w] >= m[:eLowerBoundOperatingCost][w])
    else
        @constraint(m, cThetaLowerBound[w in 1:number_of_subproblems], vTHETA[w] >= 0.0)
    end

    @expression(m, ePlanningCost, objective_function(m))

    @objective(m, Min, m[:ePlanningCost] + sum(m[:vTHETA][w] for w in 1:number_of_subproblems))

end


function process_planning_sol(m::Model,planning_variables::Vector{String})

    capacity_variables = values(m[:eAvailableCapacity])

    if any(value(vcap) < -1e-8 for vcap in capacity_variables)
        @info "Found negative capacity values, setting them to zero."
        planning_variables_values = Dict();
        all_planning_variables = all_variables(m)
        for v in all_planning_variables
            if in(v,capacity_variables)
                planning_variables_values[v] = round_small_values(value(v))
            else
                planning_variables_values[v] = value(v)
            end
        end
        planning_cost = value(x->planning_variables_values[x], m[:ePlanningCost])
        planning_variables_values = Dict([s => planning_variables_values[variable_by_name(m,s)] for s in planning_variables])
    else
        planning_cost =  value(m[:ePlanningCost])
        planning_variables_values = Dict([s=>value.(variable_by_name(m,s)) for s in planning_variables])
    end

    planning_sol =  (planning_cost = planning_cost, values = planning_variables_values)

    return planning_sol
    
end

function round_small_values(z::Float64)
    if z < -1e-8
        return 0.0
    else
        return z
    end
end