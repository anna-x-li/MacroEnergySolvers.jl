@testset "Benders subproblem diagnostics" begin
    m = Model(HiGHS.Optimizer)
    set_silent(m)
    @variable(m, x >= 0)
    @variable(m, g >= 0)
    @constraint(m, g <= x)
    @constraint(m, g == 10)
    @objective(m, Min, g)
    MES.add_slacks_to_subproblem!(m)
    problems = [Dict{Any,Any}(:model => m, :linking_variables_sub => ["x"], :subproblem_index => 7)]

    withenv("MES_BENDERS_DIAGNOSTICS" => "1") do
        result = @test_logs(
            (:info, r"stage = :local_model, subproblem = 7, batch = 1, event = :start"),
            (:info, r"node = .+worker = 1.*iteration = 3, stage = :operational, subproblem = 7, batch = 1, event = :start, rss_MiB = (\d+|missing)"),
            (:info, r"stage = :operational.*event = :end.*termination = INFEASIBLE.*primal = .*dual = "),
            (:info, r"Starting feasibility solve"),
            (:info, r"stage = :feasibility.*event = :start, rss_MiB = "),
            (:info, r"stage = :feasibility.*event = :end.*termination = OPTIMAL.*primal = FEASIBLE_POINT.*dual = FEASIBLE_POINT"),
            MES.solve_subproblems(problems, (values=Dict("x" => 8.0),), false; iteration=3)
        )
        @test result[7].theta_coeff == 0
        @test result[7].op_cost ≈ 1.0
    end

    withenv("MES_BENDERS_DIAGNOSTICS" => "0") do
        result = @test_logs MES.solve_subproblems(problems, (values=Dict("x" => 12.0),), false)
        @test result[7].theta_coeff == 1
        @test result[7].op_cost ≈ 10.0
    end
end
