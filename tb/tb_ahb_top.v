`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 13.11.2026 10:11:48
// Design Name: 
// Module Name: tb_ahb_top
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

module tb_ahb_top;

    // Clock and Reset
    reg         HCLK;
    reg         HRESETn;

    // User Request Interface
    reg         req_valid;
    reg         req_write;
    reg  [31:0] req_addr;
    reg  [31:0] req_wdata;
    reg  [2:0]  req_size;
    reg  [2:0]  req_burst;
    reg         req_busy;
    wire        req_ready;
    wire [31:0] resp_rdata;
    wire        resp_valid;
    wire        resp_error;

    // Exposed AHB-Lite Bus Signals
    wire [31:0] HADDR;
    wire        HWRITE;
    wire [2:0]  HSIZE;
    wire [2:0]  HBURST;
    wire [3:0]  HPROT;
    wire [1:0]  HTRANS;
    wire        HMASTLOCK;
    wire [31:0] HWDATA;
    wire [31:0] HRDATA;
    wire        HREADY;
    wire        HRESP;

    // Protocol Constants
    localparam [2:0] SIZE_BYTE     = 3'b000,
                     SIZE_HALFWORD = 3'b001,
                     SIZE_WORD     = 3'b010;

    localparam [2:0] BURST_SINGLE  = 3'b000,
                     BURST_INCR    = 3'b001,
                     BURST_WRAP4   = 3'b010,
                     BURST_INCR4   = 3'b011,
                     BURST_WRAP8   = 3'b100,
                     BURST_INCR8   = 3'b101,
                     BURST_WRAP16  = 3'b110,
                     BURST_INCR16  = 3'b111;

    integer error_count = 0;
    reg [31:0] read_val;

    // =========================================================================
    // DUT Instantiation (Change WAIT_CYCLES to 2 to test wait-state stalls)
    // =========================================================================
    ahb_top #(
        .WAIT_CYCLES(0)
    ) dut (
        .HCLK       (HCLK),
        .HRESETn    (HRESETn),
        .req_valid  (req_valid),
        .req_write  (req_write),
        .req_addr   (req_addr),
        .req_wdata  (req_wdata),
        .req_size   (req_size),
        .req_burst  (req_burst),
        .req_busy   (req_busy),
        .req_ready  (req_ready),
        .resp_rdata (resp_rdata),
        .resp_valid (resp_valid),
        .resp_error (resp_error),
        .HADDR      (HADDR),
        .HWRITE     (HWRITE),
        .HSIZE      (HSIZE),
        .HBURST     (HBURST),
        .HPROT      (HPROT),
        .HTRANS     (HTRANS),
        .HMASTLOCK  (HMASTLOCK),
        .HWDATA     (HWDATA),
        .HRDATA     (HRDATA),
        .HREADY     (HREADY),
        .HRESP      (HRESP)
    );

    // 100 MHz Clock Generation (10 ns period)
    initial HCLK = 1'b0;
    always #5 HCLK = ~HCLK;

    // =========================================================================
    // Reusable Verification Tasks
    // =========================================================================

    // Task: Reset the subsystem
    task apply_reset;
        begin
            HRESETn   = 1'b0;
            req_valid = 1'b0;
            req_write = 1'b0;
            req_addr  = 32'h0;
            req_wdata = 32'h0;
            req_size  = SIZE_WORD;
            req_burst = BURST_SINGLE;
            req_busy  = 1'b0;
            repeat (3) @(posedge HCLK);
            #1 HRESETn = 1'b1;
            @(posedge HCLK);
        end
    endtask

    // Task: Single Write
    task single_write;
        input [31:0] addr;
        input [31:0] data;
        input [2:0]  size;
        begin
            @(posedge HCLK);
            #1;
            req_valid = 1'b1;
            req_write = 1'b1;
            req_addr  = addr;
            req_wdata = data;
            req_size  = size;
            req_burst = BURST_SINGLE;
            req_busy  = 1'b0;
            while (!req_ready) @(posedge HCLK);
            @(posedge HCLK);
            #1;
            req_valid = 1'b0;
            req_write = 1'b0;
        end
    endtask

    // Task: Single Read and Verify
    task single_read_check;
        input [31:0] addr;
        input [31:0] expected_data;
        input [2:0]  size;
        begin
            @(posedge HCLK);
            #1;
            req_valid = 1'b1;
            req_write = 1'b0;
            req_addr  = addr;
            req_size  = size;
            req_burst = BURST_SINGLE;
            req_busy  = 1'b0;
            while (!req_ready) @(posedge HCLK);
            @(posedge HCLK);
            #1;
            req_valid = 1'b0;

            // Wait for Data Phase response
            while (!resp_valid) @(posedge HCLK);
            if (resp_rdata !== expected_data || resp_error !== 1'b0) begin
                $display("[FAIL] Read @ 0x%08h | Got: 0x%08h (err=%b) | Exp: 0x%08h",
                         addr, resp_rdata, resp_error, expected_data);
                error_count = error_count + 1;
            end else begin
                $display("[PASS] Read @ 0x%08h = 0x%08h", addr, resp_rdata);
            end
        end
    endtask

    // Task: 4-Beat Burst Write (INCR4 or WRAP4) with optional BUSY cycle on beat 2
    task burst4_write;
        input [31:0] start_addr;
        input [2:0]  burst_type;
        input        inject_busy;
        input [31:0] d0, d1, d2, d3;
        reg [31:0] beats [0:3];
        integer b;
        begin
            beats[0] = d0;
            beats[1] = d1;
            beats[2] = d2;
            beats[3] = d3;

            // Beat 0 (NONSEQ)
            @(posedge HCLK);
            #1;
            req_valid = 1'b1;
            req_write = 1'b1;
            req_addr  = start_addr;
            req_wdata = beats[0];
            req_size  = SIZE_WORD;
            req_burst = burst_type;
            req_busy  = 1'b0;
            while (!req_ready) @(posedge HCLK);

            // Beats 1 to 3 (SEQ)
            for (b = 1; b < 4; b = b + 1) begin
                @(posedge HCLK);
                #1;
                req_valid = 1'b0; // Fixed-length burst tracks beats internally
                if (inject_busy && b == 2) begin
                    req_busy = 1'b1;
                    @(posedge HCLK);
                    #1;
                    req_busy = 1'b0;
                end
                req_wdata = beats[b];
                while (!HREADY) @(posedge HCLK);
            end

            @(posedge HCLK);
            #1;
            req_wdata = 32'h0;
        end
    endtask

    // =========================================================================
    // Main Stimulus Sequence
    // =========================================================================
    initial begin
        $dumpfile("tb_ahb_top.vcd");
        $dumpvars(0, tb_ahb_top);

        $display("=== Starting AMBA AHB-Lite Verification ===");
        apply_reset();

        // 1. Single Word Write & Read
        $display("\n--- Test 1: Single Word Read/Write ---");
        single_write(32'h0000_0000, 32'hDEAD_BEEF, SIZE_WORD);
        single_write(32'h0000_0004, 32'hCAFE_BABE, SIZE_WORD);
        single_read_check(32'h0000_0000, 32'hDEAD_BEEF, SIZE_WORD);
        single_read_check(32'h0000_0004, 32'hCAFE_BABE, SIZE_WORD);

        // 2. Byte and Halfword Sub-word Writes
        $display("\n--- Test 2: Byte & Halfword Lane Writes ---");
        single_write(32'h0000_0008, 32'h1122_3344, SIZE_WORD);
        single_write(32'h0000_0009, 32'h0000_AA00, SIZE_BYTE);     // Overwrite byte[15:8]
        single_write(32'h0000_000A, 32'hFFEE_0000, SIZE_HALFWORD); // Overwrite upper halfword
        single_read_check(32'h0000_0008, 32'hFFEE_AA44, SIZE_WORD);

        // 3. INCR4 Burst with Mid-Burst BUSY Cycle
        $display("\n--- Test 3: INCR4 Burst with BUSY Cycle ---");
        burst4_write(32'h0000_0020, BURST_INCR4, 1'b1,
                     32'hA000_0001, 32'hA000_0002, 32'hA000_0003, 32'hA000_0004);
        single_read_check(32'h0000_0020, 32'hA000_0001, SIZE_WORD);
        single_read_check(32'h0000_0024, 32'hA000_0002, SIZE_WORD);
        single_read_check(32'h0000_0028, 32'hA000_0003, SIZE_WORD);
        single_read_check(32'h0000_002C, 32'hA000_0004, SIZE_WORD);

        // 4. WRAP4 Burst (Starts at 0x48 -> 0x48, 0x4C, wraps to 0x40, 0x44)
        $display("\n--- Test 4: WRAP4 Boundary Wrapping ---");
        burst4_write(32'h0000_0048, BURST_WRAP4, 1'b0,
                     32'h1111_1111, 32'h2222_2222, 32'h3333_3333, 32'h4444_4444);
        single_read_check(32'h0000_0048, 32'h1111_1111, SIZE_WORD);
        single_read_check(32'h0000_004C, 32'h2222_2222, SIZE_WORD);
        single_read_check(32'h0000_0040, 32'h3333_3333, SIZE_WORD); // Wrapped!
        single_read_check(32'h0000_0044, 32'h4444_4444, SIZE_WORD); // Wrapped!

        // 5. Undefined-Length INCR Burst (3 Beats)
        $display("\n--- Test 5: Undefined-Length INCR Burst ---");
        @(posedge HCLK);
        #1;
        req_valid = 1'b1;
        req_write = 1'b1;
        req_addr  = 32'h0000_0080;
        req_wdata = 32'h0000_0100;
        req_size  = SIZE_WORD;
        req_burst = BURST_INCR;
        @(posedge HCLK); #1; req_wdata = 32'h0000_0200;
        @(posedge HCLK); #1; req_wdata = 32'h0000_0300;
        @(posedge HCLK); #1; req_valid = 1'b0; req_write = 1'b0;
        repeat (2) @(posedge HCLK);
        single_read_check(32'h0000_0080, 32'h0000_0100, SIZE_WORD);
        single_read_check(32'h0000_0084, 32'h0000_0200, SIZE_WORD);
        single_read_check(32'h0000_0088, 32'h0000_0300, SIZE_WORD);

        // 6. Out-of-Bounds Address -> 2-Cycle ERROR Response
        $display("\n--- Test 6: Out-of-Bounds 2-Cycle ERROR Response ---");
        @(posedge HCLK);
        #1;
        req_valid = 1'b1;
        req_write = 1'b0;
        req_addr  = 32'h0000_0400; // >= 1 KB (0x400)
        req_size  = SIZE_WORD;
        req_burst = BURST_SINGLE;
        @(posedge HCLK);
        #1;
        req_valid = 1'b0;
        repeat (3) @(posedge HCLK);
        if (resp_error === 1'b1)
            $display("[PASS] Out-of-bounds access triggered resp_error = 1");
        else begin
            $display("[FAIL] Expected resp_error = 1 on out-of-bounds access");
            error_count = error_count + 1;
        end

        // Final Summary
        repeat (5) @(posedge HCLK);
        if (error_count == 0)
            $display("\n=== ALL TESTS PASSED SUCCESSFULLY ===");
        else
            $display("\n=== SIMULATION COMPLETED WITH %0d ERROR(S) ===", error_count);

        $finish;
    end

endmodule
