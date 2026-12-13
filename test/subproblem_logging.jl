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
            (:info, r"iteration=3 worker=1 node=\S+ subproblem=7 stage=operational event=before rss_mib=(\d+|missing)"),
            (:info, r"stage=operational event=after .*termination=INFEASIBLE primal=\S+ dual=\S+"),
            (:info, r"Generating feasibility cut for subproblem 7"),
            (:info, r"subproblem=7 stage=feasibility event=before rss_mib="),
            (:info, r"stage=feasibility event=after .*termination=OPTIMAL primal=FEASIBLE_POINT dual=FEASIBLE_POINT"),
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
