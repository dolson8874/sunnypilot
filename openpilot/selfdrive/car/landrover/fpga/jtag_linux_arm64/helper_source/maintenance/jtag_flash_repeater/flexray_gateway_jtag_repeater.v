`default_nettype none
module flexray_gateway_jtag_repeater (
    output wire csn, output wire sdi_dq0, input wire sdo_dq1,
    output wire wpn_dq2, output wire hldn_dq3,
    input wire CLK12M, input wire FR_RX_0, input wire FR_RX_1,
    output wire FR_TX_0, output wire FR_TX_1,
    output wire FR_TXEN_0, output wire FR_TXEN_1,
    output wire RELAY_DRV, output wire O_CAN1_TX, output wire CAN_STBY,
    input wire O_CAN1_RX
);
    // User-selected repeater level: same zero as the operating firmware.
    assign RELAY_DRV = 1'b0;
    assign O_CAN1_TX = 1'b1;
    assign CAN_STBY = 1'b1;
    // CAN RX is input-only; there is no CAN MAC, ACK or transmit state machine.

    spiOverJtag bridge (
        .csn(csn), .sdi_dq0(sdi_dq0), .sdo_dq1(sdo_dq1),
        .wpn_dq2(wpn_dq2), .hldn_dq3(hldn_dq3)
    );
    wire clk80, locked;
    helper_repeater_clock clock_generator (.clk12(CLK12M), .clk80(clk80), .locked(locked));
    // Immediate assertion on loss of lock, local synchronous reset release.
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "NO" *) reg [1:0] ready = 2'b00;
    always @(posedge clk80 or negedge locked)
        if (!locked) ready <= 2'b00;
        else ready <= {ready[0], 1'b1};
    flexray_repeater repeater (
        .clk(clk80), .rst(!ready[1]), .rx_0(FR_RX_0), .rx_1(FR_RX_1),
        .tx_0(FR_TX_0), .tx_1(FR_TX_1), .tx_en_0(FR_TXEN_0), .tx_en_1(FR_TXEN_1)
    );
endmodule

module helper_repeater_clock(input wire clk12, output wire clk80, output wire locked);
    wire input_clock, feedback, feedback_buf, generated_clock;
    IBUF input_buffer (.I(clk12), .O(input_clock));
    BUFG feedback_buffer (.I(feedback), .O(feedback_buf));
    BUFG output_buffer (.I(generated_clock), .O(clk80));
    // Existing operating-project ratios: 12 MHz * 50 / 7.5 = 80 MHz.
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(83.333),
        .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(50.000), .CLKOUT0_DIVIDE_F(7.500),
        .STARTUP_WAIT("FALSE")
    ) mmcm (
        .CLKIN1(input_clock), .CLKFBIN(feedback_buf), .CLKFBOUT(feedback),
        .CLKOUT0(generated_clock), .LOCKED(locked), .PWRDWN(1'b0), .RST(1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(),
        .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
endmodule
`default_nettype wire
