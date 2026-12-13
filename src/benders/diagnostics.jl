# Stream the planning rows once. In the Benders loop only new cuts change
# the persistent affine matrix (the stabilization constraint is temporary).
mutable struct MatrixRange
    smallest::Float64
    largest::Float64
end
MatrixRange() = MatrixRange(Inf, 0.0)

function include_row!(bounds, row)
    for term in row.terms
        a = abs(term.coefficient)
        if isfinite(a) && a > 0
            bounds.smallest = min(bounds.smallest, a)
            bounds.largest = max(bounds.largest, a)
        end
    end
end

function planning_range(m)
    bounds = MatrixRange()
    model = backend(m)
    for (F, S) in MOI.get(model, MOI.ListOfConstraintTypesPresent())
        F == MOI.ScalarAffineFunction{Float64} || continue
        for ci in MOI.get(model, MOI.ListOfConstraintIndices{F,S}())
            include_row!(bounds, MOI.get(model, MOI.ConstraintFunction(), ci))
        end
    end
    return bounds
end

function range_summary(bounds)
    bounds.largest == 0 && return (min_abs=missing, max_abs=missing, ratio=missing)
    return (min_abs=bounds.smallest, max_abs=bounds.largest,
            ratio=bounds.largest / bounds.smallest)
end

function cut_summary(solutions)
    bounds = MatrixRange()
    min_id = max_id = nothing
    slacks = Float64[]
    impossible = Int[]
    invalid = Int[]
    nonfinite = feasibility = 0
    for (w, sol) in solutions
        feasible_cut = iszero(sol.theta_coeff)
        if feasible_cut
            feasibility += 1
            isfinite(sol.op_cost) && push!(slacks, sol.op_cost)
            if sol.op_cost > 0 && all(iszero, sol.lambda)
                push!(impossible, w)
            end
        end
        bad = !isfinite(sol.op_cost)
        for x in sol.lambda
            a = abs(x)
            if !isfinite(a)
                nonfinite += 1
                bad = true
            elseif a > 0
                if a < bounds.smallest
                    bounds.smallest, min_id = a, w
                end
                if a > bounds.largest
                    bounds.largest, max_id = a, w
                end
            end
        end
        bad && push!(invalid, w)
    end
    return (; feasibility, optimality=length(solutions)-feasibility,
            lambda=range_summary(bounds), min_id, max_id,
            slack_range=isempty(slacks) ? missing : extrema(slacks),
            nonfinite, invalid, impossible)
end
