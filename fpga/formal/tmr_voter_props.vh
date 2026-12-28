// Formal properties for tmr_voter (ZV-FDIR-003), included inside tmr_voter.v
// under `ifdef FORMAL. Proved by fpga/formal/tmr_voter.sby.

    (* anyconst *) reg [WIDTH-1:0] f_ref;

    always @(*) begin
        // Unanimous match: voted matches ref, no mismatch, empty err_mask.
        if ((a == f_ref) && (b == f_ref) && (c == f_ref)) begin
            assert (voted == f_ref);
            assert (mismatch == 1'b0);
            assert (err_mask == 3'b000);
        end

        // ZV-FDIR-003: arbitrary perturbation to copy A alone.
        if ((b == f_ref) && (c == f_ref) && (a != f_ref)) begin
            assert (voted == f_ref);
            assert (mismatch == 1'b1);
            assert (err_mask == 3'b001);
        end

        // ZV-FDIR-003: arbitrary perturbation to copy B alone.
        if ((a == f_ref) && (c == f_ref) && (b != f_ref)) begin
            assert (voted == f_ref);
            assert (mismatch == 1'b1);
            assert (err_mask == 3'b010);
        end

        // ZV-FDIR-003: arbitrary perturbation to copy C alone.
        if ((a == f_ref) && (b == f_ref) && (c != f_ref)) begin
            assert (voted == f_ref);
            assert (mismatch == 1'b1);
            assert (err_mask == 3'b100);
        end

        // Consistency: mismatch iff at least one copy disagrees with voted.
        assert (mismatch == (|err_mask));

        // Reachability checks for cover task.
        cover ((mismatch == 1'b0) && (err_mask == 3'b000));
        cover ((mismatch == 1'b1) && (err_mask == 3'b001));
        cover ((mismatch == 1'b1) && (err_mask == 3'b010));
        cover ((mismatch == 1'b1) && (err_mask == 3'b100));
    end

    // Bit-exact equivalence with 2-of-3 popcount majority for every bit lane.
    genvar f_i;
    generate
        for (f_i = 0; f_i < WIDTH; f_i = f_i + 1) begin : gen_f_maj
            always @(*) begin
                assert (voted[f_i] == (({1'b0, a[f_i]} + {1'b0, b[f_i]} + {1'b0, c[f_i]}) >= 2'd2));
            end
        end
        if (WIDTH >= 2) begin : gen_cov_2bit
            always @(*) begin
                cover ((mismatch == 1'b1) && (err_mask == 3'b011));
            end
        end
        if (WIDTH >= 3) begin : gen_cov_3bit
            always @(*) begin
                cover ((mismatch == 1'b1) && (err_mask == 3'b111));
            end
        end
    endgenerate
