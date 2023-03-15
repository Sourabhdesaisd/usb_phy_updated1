// LS/FS CDR core: speed is a runtime input
//   speed = 2'd0 -> Full-Speed (12 Mbps)
//   speed = 2'd1 -> Low-Speed  (1.5 Mbps)
//   any other value is treated as Full-Speed
module usb_fs_ls_cdr_core #(
    parameter int unsigned CLK_FREQ_HZ  = 480_000_000,
    parameter int unsigned DEGLITCH_CNT = 1
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       en,
    input  logic [1:0] speed,

    input  logic       dp,
    input  logic       dm,

    output logic       dp_out,
    output logic       dm_out,
    output logic       cdr_strobe,
    output logic       recovered_clk
);

    localparam logic [1:0] USB_LS = 2'd0;
    localparam logic [1:0] USB_FS = 2'd1;

    localparam int unsigned FS_BIT_RATE_HZ = 12_000_000;
    localparam int unsigned LS_BIT_RATE_HZ = 1_500_000;

    // Oversampling ratio per speed (resolved at elaboration)
    localparam int unsigned OSR_FS = CLK_FREQ_HZ / FS_BIT_RATE_HZ;
    localparam int unsigned OSR_LS = CLK_FREQ_HZ / LS_BIT_RATE_HZ;

    // Phase counter must hold the larger OSR (LS)
    localparam int unsigned OSR_MAX = (OSR_LS > OSR_FS) ? OSR_LS : OSR_FS;
    localparam int unsigned PHASE_W = (OSR_MAX <= 2) ? 1 : $clog2(OSR_MAX);

    //================================================
    // Runtime speed-dependent values
    //================================================
    logic               is_ls;
    logic [PHASE_W-1:0] osr;           // oversampling ratio
    logic [PHASE_W-1:0] sample_phase;  // middle of the bit period
    logic               idle_dp;
    logic               idle_dm;

    assign is_ls        = (speed == USB_LS);
    assign osr          = is_ls ? PHASE_W'(OSR_LS) : PHASE_W'(OSR_FS);
    assign sample_phase = osr >> 1;
    assign idle_dp      = ~is_ls;      // FS idle J: D+ high
    assign idle_dm      =  is_ls;      // LS idle J: D- high

    //================================================
    // Speed change handling
    // Drop core_en for one cycle whenever speed changes so the
    // phase counter and sync/deglitch re-initialise for the new rate.
    //================================================
    logic [1:0] speed_q;
    logic       speed_changed;
    logic       core_en;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            speed_q <= USB_FS;
        else
            speed_q <= speed;
    end

    assign speed_changed = (speed != speed_q);
    assign core_en       = en && !speed_changed;

    // Internal signals
    logic dp_sync;
    logic dm_sync;

    logic edge_detect;

    logic [PHASE_W-1:0] phase_count;

    logic phase_valid;
    logic sample_enable;
    logic bit_boundary;

    // Configuration checks
    /* initial begin
        if ((CLK_FREQ_HZ % FS_BIT_RATE_HZ) != 0)
            $error("CLK_FREQ_HZ must be an integer multiple of FS bit rate");

        if ((CLK_FREQ_HZ % LS_BIT_RATE_HZ) != 0)
            $error("CLK_FREQ_HZ must be an integer multiple of LS bit rate");

        if (OSR_FS < 2 || (OSR_FS % 2) != 0 || OSR_LS < 2 || (OSR_LS % 2) != 0)
            $error("OSR must be an even number >= 2 for both speeds");

        if (DEGLITCH_CNT < 1)
            $error("DEGLITCH_CNT must be >= 1");
    end */

    //================================================
    // 1. Synchronizer and Deglitch
    //    (IDLE_DP / IDLE_DM parameters become idle_dp / idle_dm inputs)
    //================================================
    usb_fs_ls_sync_deglitch #(
        .DEGLITCH_CNT (DEGLITCH_CNT)
    ) u_sync_deglitch (
        .clk     (clk),
        .rst_n   (rst_n),
        .en      (core_en),
        .idle_dp (idle_dp),
        .idle_dm (idle_dm),
        .dp      (dp),
        .dm      (dm),
        .dp_sync (dp_sync),
        .dm_sync (dm_sync)
    );

    //================================================
    // 2. Edge Detection
    //    (IDLE_DP parameter becomes idle_dp input)
    //================================================
    usb_fs_ls_edge_detect u_edge_detect (
        .clk         (clk),
        .rst_n       (rst_n),
        .en          (core_en),
        .idle_dp     (idle_dp),
        .dp_sync     (dp_sync),
        .edge_detect (edge_detect)
    );

    //================================================
    // 3. Phase Counter
    //    (OSR parameter becomes osr input)
    //================================================
    usb_fs_ls_phase_counter #(
        .PHASE_W     (PHASE_W)
    ) u_phase_counter (
        .clk         (clk),
        .rst_n       (rst_n),
        .en          (core_en),
        .osr         (osr),
        .edge_detect (edge_detect),
        .phase_count (phase_count),
        .phase_valid (phase_valid)
    );

    //================================================
    // 4. Oversampling
    //    (SAMPLE_PHASE parameter becomes sample_phase input)
    //================================================
    usb_fs_ls_oversampling #(
        .PHASE_W      (PHASE_W)
    ) u_oversampling (
        .sample_phase  (sample_phase),
        .phase_count   (phase_count),
        .phase_valid   (phase_valid),
        .sample_enable (sample_enable)
    );

    // Bit boundary indication
    assign bit_boundary =
        phase_valid && (phase_count == '0);

    //================================================
    // 5. Recovered Data, Strobe and Clock
    //================================================
    always_ff @(posedge clk or negedge rst_n) begin

        if (!rst_n) begin
            dp_out        <= idle_dp;   // idle level of the selected speed
            dm_out        <= idle_dm;
            cdr_strobe    <= 1'b0;
            recovered_clk <= 1'b0;
        end
        else begin

            cdr_strobe <= 1'b0;

            if (!core_en) begin
                dp_out        <= idle_dp;
                dm_out        <= idle_dm;
                recovered_clk <= 1'b0;
            end
            else begin

                // Sample data at the bit center
                if (sample_enable) begin
                    dp_out     <= dp_sync;
                    dm_out     <= dm_sync;
                    cdr_strobe <= 1'b1;
                end

                // Recovered clock:
                // Toggle at the bit center and bit boundary
                if (sample_enable || bit_boundary)
                    recovered_clk <= ~recovered_clk;

            end
        end
    end

endmodule
