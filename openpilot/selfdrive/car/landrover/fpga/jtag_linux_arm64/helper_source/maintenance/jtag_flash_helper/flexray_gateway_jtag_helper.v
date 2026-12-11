// Board-specific maintenance wrapper. Upstream JTAG/SPI protocol is unchanged.
`default_nettype none
module flexray_gateway_jtag_helper (
    output wire csn, output wire sdi_dq0, input wire sdo_dq1,
    output wire wpn_dq2, output wire hldn_dq3,
    output wire FR_TX_0, output wire FR_TX_1,
    output wire FR_TXEN_0, output wire FR_TXEN_1,
    output wire RELAY_DRV, output wire O_CAN1_TX, output wire CAN_STBY
);
    // User-selected maintenance level (supersedes the operating-image zero).
    // The physical contact mapping remains a board-level verification item.
    assign RELAY_DRV = 1'b1;
    assign O_CAN1_TX = 1'b1;
    assign CAN_STBY = 1'b1;
    assign FR_TX_0 = 1'b1;
    assign FR_TX_1 = 1'b1;
    assign FR_TXEN_0 = 1'b1;
    assign FR_TXEN_1 = 1'b1;

    spiOverJtag bridge (
        .csn(csn), .sdi_dq0(sdi_dq0), .sdo_dq1(sdo_dq1),
        .wpn_dq2(wpn_dq2), .hldn_dq3(hldn_dq3)
    );
endmodule
`default_nettype wire
