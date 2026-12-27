`timescale 1ns / 1ps

module ahb_top #(
    parameter WAIT_CYCLES = 0
)(
    input  wire        HCLK,
    input  wire        HRESETn,
    
    input  wire        req_valid,
    input  wire        req_write,
    input  wire [31:0] req_addr,
    input  wire [31:0] req_wdata,
    input  wire [2:0]  req_size,
    input  wire [2:0]  req_burst,
    input  wire        req_busy,
    output wire        req_ready,
    output wire [31:0] resp_rdata,
    output wire        resp_valid,
    output wire        resp_error,

    output wire [31:0] HADDR,
    output wire        HWRITE,
    output wire [2:0]  HSIZE,
    output wire [2:0]  HBURST,
    output wire [3:0]  HPROT,
    output wire [1:0]  HTRANS,
    output wire        HMASTLOCK,
    output wire [31:0] HWDATA,
    output wire [31:0] HRDATA,
    output wire        HREADY,
    output wire        HRESP
);

    wire HSEL = 1'b1;

    ahb_manager u_manager (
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

    ahb_subordinate #(
        .WAIT_CYCLES (WAIT_CYCLES)
    ) u_subordinate (
        .HCLK      (HCLK),
        .HRESETn   (HRESETn),
        .HSEL      (HSEL),
        .HADDR     (HADDR),
        .HWRITE    (HWRITE),
        .HSIZE     (HSIZE),
        .HBURST    (HBURST),
        .HPROT     (HPROT),
        .HTRANS    (HTRANS),
        .HMASTLOCK (HMASTLOCK),
        .HREADY    (HREADY),
        .HWDATA    (HWDATA),
        .HRDATA    (HRDATA),
        .HREADYOUT (HREADY),
        .HRESP     (HRESP)
    );

endmodule
