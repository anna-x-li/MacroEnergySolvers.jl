# MacroEnergySolvers.jl

This repository is designed to collect solution algorithms for macro-energy system optimization models. In the future, we hope to support several algorithms that can be applied to solve these large-scale mixed integer linear programs. 

Currently, the repository includes the regularized Benders decomposition algorithm described in:

_F. Pecci and J. D. Jenkins (2025), "Regularized Benders Decomposition for High Performance Capacity Expansion Models," in IEEE Transactions on Power Systems, doi: [10.1109/TPWRS.2025.3526413](https://ieeexplore.ieee.org/document/10829583)_.

Other algorithms are possible and could be added in the future (e.g., [Nested Benders Decomposition](https://www.sciencedirect.com/science/article/abs/pii/S0377221718304466)). If you would like to develop a decomposition method for macro-energy system models, please open a pull request or get in touch with us, we welcome any contributions.

In the case of Benders decomposition, the user must generate the inputs for function `benders(planning_problem,subproblems,linking_variables_sub,setup)` where:

1. `planning_problem` is a JuMP model describing a planning problem (without auxiliary variables to estimate operating costs). The planning problem must include:
    - A JuMP expression named `eLowerBoundOperatingCost` representing an initial global under-estimator of the operating cost in each subperiod (default is `0.0`).
2. `subproblems` can be either a vector or a distributed array of `Dict`. Each dict has keys:
    - `:model =>` JuMP model of the subproblem (`Model`)
    - `:linking_variables_sub =>` linking variables that belong to the subproblem (`Vector{String}`)
    - `:subproblem_index =>` index of the subproblem as it appears in the array of subproblems (`Int64`)
3. `linking_variables_sub` is a `Dict` mapping each subproblem index to the corresponding `Vector{String}` of linking variables.
4. `setup` is a `Dict` containing the settings of the Benders run, whose defaults are:
    ```
        Dict(
        :MaxIter=> 50,
        :MaxCpuTime => 7200,
        :ConvTol => 1e-3,
        :StabParam => 0.0,
        :StabDynamic => false,
        :IntegerInvestment => false,
        :Distributed => false
    )
    ```

## Benders diagnostics

Diagnostics are on by default. To suppress detailed Gurobi output, set
`setup[:BendersSolverTrace] = false`. Set `setup[:BendersDiagnostics] = false`
to disable all new solve and matrix diagnostics, including that trace.
You can also set `MES_BENDERS_DIAGNOSTICS=0` before launching Julia to
disable diagnostics by default. An explicit `setup[:BendersDiagnostics]`
setting takes precedence.

- Search for `Benders solve` to match start and end events by node, worker,
  iteration, subproblem and stage. The one-based `batch` is the position in
  that worker's local loop. Workers can advance independently. The initial
  planning solve uses `:initial`. Each retry has its own stage.
- Compare `rss_MiB` (Linux process memory) at `:local_model`, `:operational`
  and `:feasibility`. An abrupt process kill may leave only a start event.
  These samples can miss transient peaks. A feasibility solve means that
  the first solve lacked a usable primal/dual pair. Check its termination status.
- When Gurobi.jl is loaded, the optional extension reports current and peak
  Gurobi environment allocations in GB where supported. The peak covers the
  environment lifetime and can span several solves. The first worker's first
  subproblem in iteration 0 gets native Gurobi output for both solves if needed.
  Set `setup[:BendersSolverTrace] = :all` to trace every operational and
  feasibility solve on the first worker across all iterations.
  For a previously developed checkout, run `Pkg.resolve()` in the calling
  environment and restart Julia so its manifest includes the extension.
- Search for `Benders cuts` and `Planning matrix after cuts` to compare
  absolute nonzero coefficient ranges in the scalar affine rows before and
  after each update. The summary reports linking coefficients separately,
  the IDs producing the extremes, and the range of feasibility objectives.
  `invalid` lists nonfinite cost or coefficient inputs. `impossible` flags
  positive slack with all linking coefficients exactly zero. Inspect tiny
  positive values against solver tolerances. These warnings do not filter cuts.
