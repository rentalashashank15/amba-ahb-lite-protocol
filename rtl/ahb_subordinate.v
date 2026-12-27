`timescale 1ns / 1ps

module ahb_subordinate #(
    parameter ADDR_WIDTH  = 32,
    parameter DATA_WIDTH  = 32,
    parameter MEM_WORDS   = 256, // 1 KB Memory (0x000 to 0x3FF)
    parameter WAIT_CYCLES = 0    // Configurable wait states per transfer
)(
    input  wire                    HCLK,
    input  wire                    HRESETn,
    input  wire                    HSEL,
    input  wire [ADDR_WIDTH-1:0]   HADDR,
    input  wire                    HWRITE,
    input  wire [2:0]              HSIZE,
    input  wire [2:0]              HBURST,
    input  wire [3:0]              HPROT,
    input  wire [1:0]              HTRANS,
    input  wire                    HMASTLOCK,
    input  wire                    HREADY,     // Global HREADY feedback
    input  wire [DATA_WIDTH-1:0]   HWDATA,
    output reg  [DATA_WIDTH-1:0]   HRDATA,
    output reg                     HREADYOUT,
    output reg                     HRESP
);

    localparam [1:0] TRANS_IDLE   = 2'b00,
                     TRANS_BUSY   = 2'b01,
                     TRANS_NONSEQ = 2'b10,
                     TRANS_SEQ    = 2'b11;

    // 1 KB Synchronous SRAM
    reg [DATA_WIDTH-1:0] mem [0:MEM_WORDS-1];

    // Registered Address Phase signals
    reg                  active_transfer;
    reg [ADDR_WIDTH-1:0] addr_reg;
    reg                  write_reg;
    reg [2:0]            size_reg;
    reg [3:0]            wait_cnt;
    reg                  err_phase2;

    wire valid_req = HSEL && HREADY && (HTRANS == TRANS_NONSEQ || HTRANS == TRANS_SEQ);
    wire addr_oob  = (HADDR >= (MEM_WORDS * 4)); // Out-of-bounds address check

    integer i;
    initial begin
        for (i = 0; i < MEM_WORDS; i = i + 1)
            mem[i] = 32'h0000_0000;
    end

    // =========================================================================
    // Address Phase Latching & Wait-State / 2-Cycle Error FSM
    // =========================================================================
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            active_transfer <= 1'b0;
            addr_reg        <= {ADDR_WIDTH{1'b0}};
            write_reg       <= 1'b0;
            size_reg        <= 3'b010;
            wait_cnt        <= 4'd0;
            err_phase2      <= 1'b0;
            HREADYOUT       <= 1'b1;
            HRESP           <= 1'b0;
        end else begin
            // Two-cycle AHB-Lite ERROR response handling
            if (err_phase2) begin
                HREADYOUT       <= 1'b1;
                HRESP           <= 1'b1;
                err_phase2      <= 1'b0;
                active_transfer <= 1'b0;
            end
            // Wait-state countdown
            else if (wait_cnt > 0) begin
                wait_cnt  <= wait_cnt - 4'd1;
                HREADYOUT <= (wait_cnt == 4'd1);
            end
            // Sample new Address Phase when bus is ready
            else if (HREADY) begin
                HRESP <= 1'b0;
                if (valid_req) begin
                    if (addr_oob) begin
                        // Cycle 1 of ERROR: HRESP=1, HREADYOUT=0
                        HREADYOUT       <= 1'b0;
                        HRESP           <= 1'b1;
                        err_phase2      <= 1'b1;
                        active_transfer <= 1'b0;
                    end else begin
                        active_transfer <= 1'b1;
                        addr_reg        <= HADDR;
                        write_reg       <= HWRITE;
                        size_reg        <= HSIZE;
                        if (WAIT_CYCLES > 0) begin
                            wait_cnt  <= WAIT_CYCLES[3:0];
                            HREADYOUT <= 1'b0;
                        end else begin
                            HREADYOUT <= 1'b1;
                        end
                    end
                end else begin
                    active_transfer <= 1'b0;
                    HREADYOUT       <= 1'b1;
                end
            end
        end
    end

    // =========================================================================
    // Data Phase Read / Write Execution (Supports Byte, Halfword, Word)
    // =========================================================================
    wire [7:0] word_idx = addr_reg[9:2];

    always @(posedge HCLK) begin
        if (active_transfer && HREADYOUT && !HRESP) begin
            if (write_reg) begin
                case (size_reg)
                    3'b000: begin // Byte Write
                        case (addr_reg[1:0])
                            2'b00: mem[word_idx][7:0]   <= HWDATA[7:0];
                            2'b01: mem[word_idx][15:8]  <= HWDATA[15:8];
                            2'b10: mem[word_idx][23:16] <= HWDATA[23:16];
                            2'b11: mem[word_idx][31:24] <= HWDATA[31:24];
                        endcase
                    end
                    3'b001: begin // Halfword Write
                        if (addr_reg[1] == 1'b0)
                            mem[word_idx][15:0]  <= HWDATA[15:0];
                        else
                            mem[word_idx][31:16] <= HWDATA[31:16];
                    end
                    default: begin // Word Write (32-bit)
                        mem[word_idx] <= HWDATA;
                    end
                endcase
            end
        end
    end

    // Combinational Read Data Path during Data Phase
    always @(*) begin
        if (active_transfer && !write_reg)
            HRDATA = mem[word_idx];
        else
            HRDATA = 32'h0000_0000;
    end

endmodule
