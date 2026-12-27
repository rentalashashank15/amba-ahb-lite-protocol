`timescale 1ns / 1ps

module ahb_manager #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32
)(
    // Global Signals
    input  wire                    HCLK,
    input  wire                    HRESETn,

    // User / Host Request Interface
    input  wire                    req_valid,
    input  wire                    req_write,
    input  wire [ADDR_WIDTH-1:0]   req_addr,
    input  wire [DATA_WIDTH-1:0]   req_wdata,
    input  wire [2:0]              req_size,
    input  wire [2:0]              req_burst,
    input  wire                    req_busy,      // Inject BUSY cycle mid-burst
    output wire                    req_ready,     // Ready to accept next beat
    output reg  [DATA_WIDTH-1:0]   resp_rdata,
    output reg                     resp_valid,
    output reg                     resp_error,

    // AHB-Lite Master Interface
    output reg  [ADDR_WIDTH-1:0]   HADDR,
    output reg                     HWRITE,
    output reg  [2:0]              HSIZE,
    output reg  [2:0]              HBURST,
    output reg  [3:0]              HPROT,
    output reg  [1:0]              HTRANS,
    output reg                     HMASTLOCK,
    output reg  [DATA_WIDTH-1:0]   HWDATA,
    input  wire [DATA_WIDTH-1:0]   HRDATA,
    input  wire                    HREADY,
    input  wire                    HRESP
);

    // HTRANS Encodings
    localparam [1:0] TRANS_IDLE   = 2'b00,
                     TRANS_BUSY   = 2'b01,
                     TRANS_NONSEQ = 2'b10,
                     TRANS_SEQ    = 2'b11;

    // HBURST Encodings
    localparam [2:0] BURST_SINGLE = 3'b000,
                     BURST_INCR   = 3'b001,
                     BURST_WRAP4  = 3'b010,
                     BURST_INCR4  = 3'b011,
                     BURST_WRAP8  = 3'b100,
                     BURST_INCR8  = 3'b101,
                     BURST_WRAP16 = 3'b110,
                     BURST_INCR16 = 3'b111;

    // Internal Burst Tracking Registers
    reg [4:0]            beat_cnt;
    reg [4:0]            beat_total;
    reg                  burst_active;
    reg [ADDR_WIDTH-1:0] next_addr;

    // Pipeline registers for Data Phase alignment
    reg                  data_phase_valid;
    reg                  data_phase_write;
    reg [DATA_WIDTH-1:0] wdata_pipe;

    // Helper Function: Total beats for fixed-length bursts
    function [4:0] get_burst_length;
        input [2:0] burst;
        begin
            case (burst)
                BURST_SINGLE:              get_burst_length = 5'd1;
                BURST_WRAP4, BURST_INCR4:  get_burst_length = 5'd4;
                BURST_WRAP8, BURST_INCR8:  get_burst_length = 5'd8;
                BURST_WRAP16, BURST_INCR16:get_burst_length = 5'd16;
                default:                   get_burst_length = 5'd1; // INCR handled dynamically
            endcase
        end
    endfunction

    // Helper Function: Next Address Calculation (Handles Wrapping Boundaries)
    function [ADDR_WIDTH-1:0] calc_next_addr;
        input [ADDR_WIDTH-1:0] curr_addr;
        input [2:0]            size;
        input [2:0]            burst;
        reg   [ADDR_WIDTH-1:0] step;
        reg   [ADDR_WIDTH-1:0] wrap_mask;
        begin
            step = (32'd1 << size); // 1, 2, or 4 bytes
            case (burst)
                BURST_WRAP4: begin
                    wrap_mask = (step << 2) - 1; // 4 beats * step - 1
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                BURST_WRAP8: begin
                    wrap_mask = (step << 3) - 1; // 8 beats * step - 1
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                BURST_WRAP16: begin
                    wrap_mask = (step << 4) - 1; // 16 beats * step - 1
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                default: begin
                    calc_next_addr = curr_addr + step;
                end
            endcase
        end
    endfunction

    // Ready to accept a new beat from user logic when HREADY is high and not stalled
    assign req_ready = HREADY && (!burst_active || (beat_cnt == beat_total) || (HBURST == BURST_INCR));

    // =========================================================================
    // Address Phase Control Logic
    // =========================================================================
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            HADDR        <= {ADDR_WIDTH{1'b0}};
            HWRITE       <= 1'b0;
            HSIZE        <= 3'b010;
            HBURST       <= BURST_SINGLE;
            HPROT        <= 4'b0011; // Data, Privileged, Non-bufferable, Non-cacheable
            HTRANS       <= TRANS_IDLE;
            HMASTLOCK    <= 1'b0;
            burst_active <= 1'b0;
            beat_cnt     <= 5'd0;
            beat_total   <= 5'd0;
            wdata_pipe   <= {DATA_WIDTH{1'b0}};
        end else if (HREADY) begin
            // 1. Currently inside an active multi-beat burst
            if (burst_active) begin
                if (HBURST == BURST_INCR) begin
                    // Undefined-length INCR burst continues as long as req_valid stays high
                    if (req_valid && req_busy) begin
                        HTRANS <= TRANS_BUSY;
                    end else if (req_valid) begin
                        HTRANS     <= TRANS_SEQ;
                        HADDR      <= calc_next_addr(HADDR, HSIZE, HBURST);
                        wdata_pipe <= req_wdata;
                    end else begin
                        HTRANS       <= TRANS_IDLE;
                        burst_active <= 1'b0;
                    end
                end else begin
                    // Fixed-length bursts (WRAP4/8/16, INCR4/8/16)
                    if (beat_cnt < beat_total) begin
                        if (req_busy) begin
                            HTRANS <= TRANS_BUSY;
                        end else begin
                            HTRANS     <= TRANS_SEQ;
                            HADDR      <= calc_next_addr(HADDR, HSIZE, HBURST);
                            beat_cnt   <= beat_cnt + 5'd1;
                            wdata_pipe <= req_wdata;
                        end
                    end else begin
                        // Fixed burst finished; check if a back-to-back request is queued
                        if (req_valid) begin
                            HADDR        <= req_addr;
                            HWRITE       <= req_write;
                            HSIZE        <= req_size;
                            HBURST       <= req_burst;
                            HTRANS       <= TRANS_NONSEQ;
                            wdata_pipe   <= req_wdata;
                            beat_cnt     <= 5'd1;
                            beat_total   <= get_burst_length(req_burst);
                            burst_active <= (req_burst != BURST_SINGLE);
                        end else begin
                            HTRANS       <= TRANS_IDLE;
                            burst_active <= 1'b0;
                            beat_cnt     <= 5'd0;
                        end
                    end
                end
            end
            // 2. Idle bus; start a new transfer if req_valid is asserted
            else if (req_valid) begin
                HADDR        <= req_addr;
                HWRITE       <= req_write;
                HSIZE        <= req_size;
                HBURST       <= req_burst;
                HTRANS       <= TRANS_NONSEQ;
                wdata_pipe   <= req_wdata;
                beat_cnt     <= 5'd1;
                beat_total   <= get_burst_length(req_burst);
                burst_active <= (req_burst != BURST_SINGLE);
            end else begin
                HTRANS <= TRANS_IDLE;
            end
        end
    end

    // =========================================================================
    // Data Phase Pipeline Logic (1 cycle after Address Phase)
    // =========================================================================
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            data_phase_valid <= 1'b0;
            data_phase_write <= 1'b0;
            HWDATA           <= {DATA_WIDTH{1'b0}};
            resp_rdata       <= {DATA_WIDTH{1'b0}};
            resp_valid       <= 1'b0;
            resp_error       <= 1'b0;
        end else if (HREADY) begin
            // Sample previous Data Phase result
            resp_valid <= data_phase_valid && !data_phase_write;
            resp_rdata <= HRDATA;
            resp_error <= HRESP;

            // Advance Address Phase transfer into Data Phase
            if (HTRANS == TRANS_NONSEQ || HTRANS == TRANS_SEQ) begin
                data_phase_valid <= 1'b1;
                data_phase_write <= HWRITE;
                if (HWRITE)
                    HWDATA <= wdata_pipe;
            end else begin
                data_phase_valid <= 1'b0;
                data_phase_write <= 1'b0;
            end
        end else begin
            resp_valid <= 1'b0;
        end
    end

endmodule
