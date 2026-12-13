@testset "Benders diagnostics" begin
    @testset "successful planning retry preserves both statuses" begin
        m = Model(HiGHS.Optimizer)
        set_silent(m)
        @variable(m, 0 <= x <= 2)
        @constraint(m, demand, x >= 3)
        @expression(m, eAvailableCapacity[i=1:1], x)
        @expression(m, ePlanningCost, 2x)
        @objective(m, Min, 2x)
        calls = Ref(0)
        set_optimize_hook(m, function(model; kwargs...)
            calls[] += 1
            calls[] == 2 && set_normalized_rhs(demand, 1)
            optimize!(model; ignore_optimize_hook=true)
        end)
        sol, lb = @test_logs (:info, r"stage = :planning,.*start") (:info, r"planning,.*INFEASIBLE") (:info, r"planning_retry.*start") (:info, r"planning_retry.*OPTIMAL") MES.solve_planning_problem(m, ["x"])
        @test sol.values["x"] ≈ 1
        @test lb ≈ 2
        @test get_attribute(m, MOI.Silent())
    end

    @testset "cut ranges and anomalous subproblem IDs" begin
        cuts = Dict(1 => (lambda=[-0.01], op_cost=1.0, theta_coeff=0),
                    2 => (lambda=[100.0], op_cost=2.0, theta_coeff=1))
        s = MES.cut_summary(cuts)
        @test s.feasibility == s.optimality == 1
        @test s.slack_range == (1.0, 1.0)
        @test (s.min_id, s.max_id, s.lambda.ratio) == (1, 2, 10000.0)
        m = Model(HiGHS.Optimizer)
        @variable(m, x)
        @variable(m, vTHETA[1:2])
        @constraint(m, 2x >= 1)
        bounds = MES.planning_range(m)
        @test MES.range_summary(bounds).ratio == 1
        MES.update_planning_problem_multi_cuts!(m, cuts, (values=Dict("x"=>0.0),),
            Dict(1=>["x"], 2=>["x"]); iteration=0, matrix_range=bounds)
        @test MES.range_summary(bounds) == MES.range_summary(MES.planning_range(m))
        @test MES.range_summary(bounds).ratio == 10000
        cuts[3] = (lambda=[0.0], op_cost=1.0, theta_coeff=0)
        cuts[4] = (lambda=[NaN, Inf], op_cost=1.0, theta_coeff=0)
        s = MES.cut_summary(cuts)
        @test s.impossible == [3]
        @test s.invalid == [4]
        @test s.nonfinite == 2
        @test ismissing(MES.cut_summary(Dict()).lambda.ratio)
    end

    @testset "sequential subproblem context" begin
        subs = Dict{Any,Any}[]
        for w in 1:2
            m = Model(HiGHS.Optimizer)
            set_silent(m)
            @variable(m, x)
            @variable(m, y >= 0)
            @constraint(m, y >= x)
            @objective(m, Min, y)
            push!(subs, Dict(:model=>m, :linking_variables_sub=>["x"], :subproblem_index=>w))
        end
        plan = (values=Dict("x"=>1.0),)
        results = @test_logs (:info, r"iteration = 3.*subproblem = 2, batch = 2.*rss_MiB") match_mode=:any MES.solve_subproblems(subs, plan, false; iteration=3, verbose=true)
        @test length(results) == 2
        @test_logs MES.solve_subproblems(subs, plan, false; diagnostics=false)
    end
end
