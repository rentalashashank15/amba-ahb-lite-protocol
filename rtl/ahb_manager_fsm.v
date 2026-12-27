`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 13.11.2026 09:28:41
// Design Name: 
// Module Name: ahb_manager_fsm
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


`timescale 1ns / 1ps

module ahb_manager_fsm #(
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
    input  wire                    req_busy,
    output wire                    req_ready,
    output reg  [DATA_WIDTH-1:0]   resp_rdata,
    output reg                     resp_valid,
    output reg                     resp_error,

    // AHB-Lite Manager Interface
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

    // =========================================================================
    // FSM State Encodings
    // =========================================================================
    localparam [2:0] ST_IDLE   = 3'b000,
                     ST_NONSEQ = 3'b001,
                     ST_SEQ    = 3'b010,
                     ST_BUSY   = 3'b011,
                     ST_ERROR  = 3'b100;

    // AHB HTRANS Encodings
    localparam [1:0] TRANS_IDLE   = 2'b00,
                     TRANS_BUSY   = 2'b01,
                     TRANS_NONSEQ = 2'b10,
                     TRANS_SEQ    = 2'b11;

    // AHB HBURST Encodings
    localparam [2:0] BURST_SINGLE = 3'b000,
                     BURST_INCR   = 3'b001,
                     BURST_WRAP4  = 3'b010,
                     BURST_INCR4  = 3'b011,
                     BURST_WRAP8  = 3'b100,
                     BURST_INCR8  = 3'b101,
                     BURST_WRAP16 = 3'b110,
                     BURST_INCR16 = 3'b111;

    reg [2:0]            state, next_state;
    reg [4:0]            beat_cnt;
    reg [4:0]            beat_total;
    reg [DATA_WIDTH-1:0] wdata_pipe;
    reg                  data_phase_valid;
    reg                  data_phase_write;

    // =========================================================================
    // Helper Functions
    // =========================================================================
    function [4:0] get_burst_length;
        input [2:0] burst;
        begin
            case (burst)
                BURST_SINGLE:               get_burst_length = 5'd1;
                BURST_WRAP4,  BURST_INCR4:  get_burst_length = 5'd4;
                BURST_WRAP8,  BURST_INCR8:  get_burst_length = 5'd8;
                BURST_WRAP16, BURST_INCR16: get_burst_length = 5'd16;
                default:                    get_burst_length = 5'd1;
            endcase
        end
    endfunction

    function [ADDR_WIDTH-1:0] calc_next_addr;
        input [ADDR_WIDTH-1:0] curr_addr;
        input [2:0]            size;
        input [2:0]            burst;
        reg   [ADDR_WIDTH-1:0] step;
        reg   [ADDR_WIDTH-1:0] wrap_mask;
        begin
            step = (32'd1 << size);
            case (burst)
                BURST_WRAP4: begin
                    wrap_mask      = (step << 2) - 1;
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                BURST_WRAP8: begin
                    wrap_mask      = (step << 3) - 1;
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                BURST_WRAP16: begin
                    wrap_mask      = (step << 4) - 1;
                    calc_next_addr = (curr_addr & ~wrap_mask) | ((curr_addr + step) & wrap_mask);
                end
                default: calc_next_addr = curr_addr + step;
            endcase
        end
    endfunction

    // Upstream host handshake
    assign req_ready = HREADY && (
        (state == ST_IDLE) ||
        (state == ST_NONSEQ && HBURST == BURST_SINGLE) ||
        (state == ST_SEQ    && beat_cnt == beat_total) ||
        (HBURST == BURST_INCR && (state == ST_NONSEQ || state == ST_SEQ))
    );

    // =========================================================================
    // 1. State Register (Sequential)
    // =========================================================================
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn)
            state <= ST_IDLE;
        else if (HREADY || HRESP)
            state <= next_state;
    end

    // =========================================================================
    // 2. Next-State Logic (Combinational)
    // =========================================================================
    always @(*) begin
        next_state = state;
        case (state)
            ST_IDLE: begin
                if (req_valid)
                    next_state = ST_NONSEQ;
                else
                    next_state = ST_IDLE;
            end

            ST_NONSEQ: begin
                if (HRESP)
                    next_state = ST_ERROR;
                else if (HBURST == BURST_SINGLE)
                    next_state = req_valid ? ST_NONSEQ : ST_IDLE;
                else if (HBURST == BURST_INCR) begin
                    if (!req_valid)
                        next_state = ST_IDLE;
                    else if (req_busy)
                        next_state = ST_BUSY;
                    else
                        next_state = ST_SEQ;
                end else begin
                    // Fixed-length multi-beat burst (4, 8, or 16 beats)
                    if (req_busy)
                        next_state = ST_BUSY;
                    else
                        next_state = ST_SEQ;
                end
            end

            ST_SEQ: begin
                if (HRESP)
                    next_state = ST_ERROR;
                else if (HBURST == BURST_INCR) begin
                    if (!req_valid)
                        next_state = ST_IDLE;
                    else if (req_busy)
                        next_state = ST_BUSY;
                    else
                        next_state = ST_SEQ;
                end else begin
                    if (beat_cnt < beat_total)
                        next_state = req_busy ? ST_BUSY : ST_SEQ;
                    else
                        next_state = req_valid ? ST_NONSEQ : ST_IDLE;
                end
            end

            ST_BUSY: begin
                if (HRESP)
                    next_state = ST_ERROR;
                else if (HBURST == BURST_INCR && !req_valid)
                    next_state = ST_IDLE;
                else if (!req_busy)
                    next_state = ST_SEQ;
                else
                    next_state = ST_BUSY;
            end

            ST_ERROR: begin
                // Cancel remaining burst on error and return to IDLE once HREADY is high
                if (HREADY)
                    next_state = ST_IDLE;
                else
                    next_state = ST_ERROR;
            end

            default: next_state = ST_IDLE;
        endcase
    end

    // =========================================================================
    // 3. Address Phase Output & Datapath Logic (Sequential)
    // =========================================================================
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            HADDR      <= {ADDR_WIDTH{1'b0}};
            HWRITE     <= 1'b0;
            HSIZE      <= 3'b010;
            HBURST     <= BURST_SINGLE;
            HPROT      <= 4'b0011; // Data, Privileged, Non-bufferable, Non-cacheable
            HTRANS     <= TRANS_IDLE;
            HMASTLOCK  <= 1'b0;
            beat_cnt   <= 5'd0;
            beat_total <= 5'd0;
            wdata_pipe <= {DATA_WIDTH{1'b0}};
        end else if (HRESP) begin
            // Immediately cancel pipelined address phase on ERROR
            HTRANS     <= TRANS_IDLE;
            beat_cnt   <= 5'd0;
            beat_total <= 5'd0;
        end else if (HREADY) begin
            case (next_state)
                ST_IDLE: begin
                    HTRANS     <= TRANS_IDLE;
                    beat_cnt   <= 5'd0;
                    beat_total <= 5'd0;
                end

                ST_NONSEQ: begin
                    HADDR      <= req_addr;
                    HWRITE     <= req_write;
                    HSIZE      <= req_size;
                    HBURST     <= req_burst;
                    HTRANS     <= TRANS_NONSEQ;
                    wdata_pipe <= req_wdata;
                    beat_cnt   <= 5'd1;
                    beat_total <= get_burst_length(req_burst);
                end

                ST_SEQ: begin
                    HTRANS     <= TRANS_SEQ;
                    HADDR      <= calc_next_addr(HADDR, HSIZE, HBURST);
                    wdata_pipe <= req_wdata;
                    if (HBURST != BURST_INCR)
                        beat_cnt <= beat_cnt + 5'd1;
                end

                ST_BUSY: begin
                    HTRANS <= TRANS_BUSY;
                    // Hold HADDR and beat_cnt unchanged during BUSY cycle
                end

                ST_ERROR: begin
                    HTRANS     <= TRANS_IDLE;
                    beat_cnt   <= 5'd0;
                    beat_total <= 5'd0;
                end
            endcase
        end
    end

    // =========================================================================
    // 4. Data Phase Pipeline Alignment (1 Cycle After Address Phase)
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
            resp_valid <= data_phase_valid && !data_phase_write && !HRESP;
            resp_rdata <= HRDATA;
            resp_error <= HRESP;

            if ((HTRANS == TRANS_NONSEQ || HTRANS == TRANS_SEQ) && !HRESP) begin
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
