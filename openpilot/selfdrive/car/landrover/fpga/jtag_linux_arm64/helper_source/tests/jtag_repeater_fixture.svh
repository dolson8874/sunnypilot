    // Independent data fixture: known bit patterns in alternating directions,
    // with local PHY echo returning after 25/50/75 ns. SPI traffic runs in parallel.
    reg clk12=0,stimulus0=1,stimulus1=1;
    always #41.6665 clk12=~clk12;
    reg can_rx=1;
    always #375 can_rx=~can_rx;
    reg echo0=1,echo1=1;
    integer echo_delay=25;
    always @(tx0) echo0 <= #(echo_delay) tx0;
    always @(tx1) echo1 <= #(echo_delay) tx1;
    wire rx0=stimulus0 & echo0;
    wire rx1=stimulus1 & echo1;
    reg active0=0,active1=0,stop_traffic=0;
    reg [15:0] pattern=16'hb17d;
    integer packets0=0,packets1=0,bit_checks=0;
    integer phase=0,bit_number=0;
    reg sampled0,sampled1,previous_tx0,previous_tx1;
    reg check_data=0;
    initial begin
        wait(dut.ready[1]===1'b1);
        repeat(4) @(posedge dut.clk80);
        check_data=1;
        forever begin
            if(stop_traffic) begin
                @(negedge dut.clk80);stimulus0=1;stimulus1=1;active0=0;active1=0;
                #2000;
            end else begin
                for(phase=0;phase<2;phase=phase+1) begin
                    if(!stop_traffic) begin
                        echo_delay=25+25*((packets0+packets1)%3);
                        @(negedge dut.clk80);
                        active0=(phase==0);active1=(phase==1);
                        for(bit_number=0;bit_number<96;bit_number=bit_number+1) begin
                            pattern={pattern[14:0],pattern[15]^pattern[13]^pattern[12]^pattern[10]};
                            if(phase==0) stimulus0=pattern[0];else stimulus1=pattern[0];
                            repeat(8) @(posedge dut.clk80);
                            @(negedge dut.clk80);
                        end
                        stimulus0=1;stimulus1=1;
                        active0=0;active1=0;
                        repeat(120) @(posedge dut.clk80);
                        #0.100;
                        if({txen0,txen1}!==2'b11) $fatal(1,"Idle TXEN did not release");
                        if(phase==0) packets0=packets0+1;else packets1=packets1+1;
                    end
                end
            end
        end
    end
    always @(posedge dut.clk80) begin
        sampled0=stimulus0;sampled1=stimulus1;
        previous_tx0=tx0;previous_tx1=tx1;
        #0.100;
        if(check_data && dut.ready[1]===1'b1) begin
            if(active0) begin
                if(tx1!==sampled0 || tx0!==1'b1) $fatal(1,"Direction0 raw bit/echo mismatch");
                bit_checks=bit_checks+1;
            end
            if(active1) begin
                if(tx0!==sampled1 || tx1!==1'b1) $fatal(1,"Direction1 raw bit/echo mismatch");
                bit_checks=bit_checks+1;
            end
            if(previous_tx0===1'b0 && txen0!==1'b0) $fatal(1,"Direction0 low TXEN");
            if(previous_tx1===1'b0 && txen1!==1'b0) $fatal(1,"Direction1 low TXEN");
        end
    end

    task automatic check_repeater_completion;
        stop_traffic=1;
        wait(!active0 && !active1);
        #3000;
        if(packets0<10 || packets1<10 || bit_checks<1000) $fatal(1,"Insufficient repeater coverage");
        check_data=0;
        // Reset must disable TX even when JTAG is not providing any clocks.
        force dut.locked=1'b0;
        #100;
        if({tx0,tx1,txen0,txen1}!==4'b1111) $fatal(1,"Loss-of-lock output reset");
        if(relay!==1'b0) $fatal(1,"Relay changed during loss of lock");
        release dut.locked;
        wait(dut.ready[1]===1'b1);
        repeat(4) @(posedge dut.clk80);
        $display("REPEATER_TRAFFIC_PASS packets0=%0d packets1=%0d bit_checks=%0d echo_ns=25/50/75 reset=PASS",packets0,packets1,bit_checks);
    endtask
