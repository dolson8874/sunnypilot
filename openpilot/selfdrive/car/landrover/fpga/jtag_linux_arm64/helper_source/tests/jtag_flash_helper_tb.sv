`timescale 1ns/1ps
module jtag_flash_helper_tb;
    wire tx0,tx1,txen0,txen1,relay,can_tx,can_stby;
    wire csn,mosi,miso,wpn,hldn;
    flexray_gateway_jtag_helper dut (
        .csn(csn),.sdi_dq0(mosi),.sdo_dq1(miso),.wpn_dq2(wpn),.hldn_dq3(hldn),
        .FR_TX_0(tx0),.FR_TX_1(tx1),.FR_TXEN_0(txen0),.FR_TXEN_1(txen1),
        .RELAY_DRV(relay),.O_CAN1_TX(can_tx),.CAN_STBY(can_stby)
    );
    helper_flash_model flash (
        .csn(csn),.sck(dut.bridge.spi_clk),.mosi(mosi),.miso(miso)
    );
    reg sel=0,capture=0,update=0,shift=0,drck=0,tdi=0;
    reg vsel=0,vcap=0,vshift=0,vdrck=0,vtdi=0;
    integer comparisons=0,transactions=0;
    reg compare=0;
    always begin
        #20;
        if (compare) begin
            comparisons=comparisons+1;
            if ({relay,can_tx,can_stby,tx0,tx1,txen0,txen1} !== 7'b1111111)
                $fatal(1,"Maintenance output changed");
        end
    end
    initial begin #200;compare=1;end

    byte packet[0:519], received[0:519], data_bytes[0:511], read_bytes[0:511];
    function automatic byte reverse_byte(input byte value);
        integer n;
        for(n=0;n<8;n=n+1) reverse_byte[n]=value[7-n];
    endfunction
    task automatic jbit(input bit value,output bit result);
        tdi=value;
        #499;
        result=dut.bridge.tdo;
        drck=1;
        #500; drck=0;
        #1;
    endtask
    // Exact pinned Xilinx::spi_put_v2 framing, including its extra receive bit.
    task automatic spi_command(input byte command,input integer length,input bit reading);
        integer real_len,header_len,count,total_bits,index,n;
        bit sampled;
        byte mode;
        real_len=length+1;
        mode=(real_len>32)?0:1;
        header_len=(mode==0)?2:1;
        for(index=0;index<520;index=index+1) begin packet[index]=0;received[index]=0;end
        packet[0]=((real_len & 31)<<3)|(mode<<1)|1;
        if(mode==0) packet[1]=(real_len>>5)&255;
        packet[header_len]=reverse_byte(command);
        for(index=0;index<length;index=index+1)
            packet[header_len+1+index]=reading?0:reverse_byte(data_bytes[index]);
        sel=1; capture=1; shift=0;
        jbit(0,sampled);
        capture=0;shift=1;
        total_bits=(header_len+real_len)*8+(reading?8:1);
        for(count=0;count<total_bits;count=count+1) begin
            jbit(packet[count/8][count%8],sampled);
            received[count/8][count%8]=sampled;
        end
        shift=0;update=1;jbit(0,sampled);update=0;sel=0;
        for(index=0;index<length;index=index+1) begin
            n=index+header_len+1;
            read_bytes[index]=reverse_byte((received[n]&8'hfe)>>1)|(received[n+1]&1);
        end
        #1000;
        if(csn!==1 || wpn!==1 || hldn!==1) $fatal(1,"SPI idle/protection pins");
        transactions=transactions+1;
    endtask
    task automatic check_version;
        reg[47:0] bits_received;
        integer n;
        bits_received=0;vsel=1;vcap=1;vdrck=0;
        #500;vdrck=1;#500;vdrck=0;vcap=0;vshift=1;
        for(n=0;n<48;n=n+1) begin
            vtdi=(n==0);#499;
            bits_received[n]=dut.bridge.ver_tdo;
            vdrck=1;#500;vdrck=0;#1;
        end
        vsel=0;vshift=0;
        if(bits_received[47:8]!==40'h30_30_2e_32_30)
            $fatal(1,"USER4 version mismatch %h",bits_received);
        $display("HELPER_VERSION_PASS 02.00");
    endtask
    // Pinned Xilinx::spi_wait uses mode 2 and keeps CS active across polls.
    task automatic poll_status(input byte expected);
        byte hdr,cmd,lo,hi,status_byte;
        integer k,poll;
        bit sample;
        hdr=8'h05;cmd=reverse_byte(8'h05);
        sel=1;capture=1;shift=0;jbit(0,sample);capture=0;shift=1;
        for(k=0;k<8;k=k+1) jbit(hdr[k],sample);
        for(k=0;k<8;k=k+1) jbit(cmd[k],sample);
        for(poll=0;poll<4;poll=poll+1) begin
            lo=0;hi=0;
            for(k=0;k<8;k=k+1) begin jbit(0,sample);lo[k]=sample;end
            for(k=0;k<8;k=k+1) begin jbit(0,sample);hi[k]=sample;end
            status_byte=reverse_byte((lo&8'hfe)>>1)|(hi&1);
            if(status_byte!==expected || csn!==0) $fatal(1,"Continuous status poll");
        end
        shift=0;update=1;jbit(0,sample);update=0;sel=0;#1000;
        if(csn!==1) $fatal(1,"Continuous poll did not release CS");
        transactions=transactions+1;
    endtask
    integer n;
    initial begin
        // Drive primitive outputs only in simulation. Production HDL is intact.
        force dut.bridge.sel=sel;force dut.bridge.capture=capture;
        force dut.bridge.update=update;force dut.bridge.shift=shift;
        force dut.bridge.drck=drck;force dut.bridge.tdi=tdi;
        force dut.bridge.ver_sel=vsel;force dut.bridge.ver_cap=vcap;
        force dut.bridge.ver_shift=vshift;force dut.bridge.ver_drck=vdrck;
        force dut.bridge.ver_tdi=vtdi;
        wait(compare);
        check_version();
        spi_command(8'h9f,3,1);
        if({read_bytes[0],read_bytes[1],read_bytes[2]}!==24'h20ba18)
            $fatal(1,"JEDEC mismatch %h %h %h",read_bytes[0],read_bytes[1],read_bytes[2]);
        spi_command(8'h05,1,1);
        if(read_bytes[0]!==0) $fatal(1,"Initial status");
        poll_status(0);
        spi_command(8'h06,0,0);
        spi_command(8'h05,1,1);
        if(read_bytes[0]!==2) $fatal(1,"WREN status");
        poll_status(2);
        data_bytes[0]=8'h01;data_bytes[1]=8'h23;data_bytes[2]=8'h00;
        for(n=0;n<256;n=n+1) data_bytes[3+n]=(n*37+11)&255;
        spi_command(8'h02,259,0);
        spi_command(8'h05,1,1);
        if(read_bytes[0]!==0) $fatal(1,"Program did not clear WEL");
        data_bytes[0]=8'h01;data_bytes[1]=8'h23;data_bytes[2]=8'h00;
        // Read command must send address then dummy bytes, not all-zero TX.
        spi_read_page();
        for(n=0;n<256;n=n+1)
            if(read_bytes[n+3]!==byte'((n*37+11)&255)) $fatal(1,"Page verify byte %0d",n);
        spi_command(8'h06,0,0);
        data_bytes[0]=8'h01;data_bytes[1]=8'h00;data_bytes[2]=8'h00;
        spi_command(8'hd8,3,0);
        spi_read_page();
        for(n=0;n<256;n=n+1) if(read_bytes[n+3]!==8'hff) $fatal(1,"Erase verify");
        // Aborted transfer must release CS on UPDATE and recover next command.
        sel=1;capture=1;#1000;capture=0;shift=1;
        begin bit ignored; repeat(12) jbit(1,ignored); end
        shift=0;update=1;#1000;update=0;sel=0;
        spi_command(8'h9f,3,1);
        if({read_bytes[0],read_bytes[1],read_bytes[2]}!==24'h20ba18) $fatal(1,"Abort recovery");
        if(comparisons<1000) $fatal(1,"Pin retention coverage");
        $display("TEST_SUMMARY jtag_flash_helper failures=0 transactions=%0d pin_checks=%0d",transactions,comparisons);
        $finish;
    end
    // Read with explicit address using same v2 framing/decoding.
    task automatic spi_read_page;
        integer i,ct;
        bit sample;
        for(i=0;i<520;i=i+1) begin packet[i]=0;received[i]=0;end
        packet[0]=((260&31)<<3)|1;packet[1]=(260>>5);
        packet[2]=reverse_byte(8'h03);
        packet[3]=reverse_byte(8'h01);packet[4]=reverse_byte(8'h23);packet[5]=0;
        sel=1;capture=1;shift=0;jbit(0,sample);capture=0;shift=1;
        for(ct=0;ct<(262*8+8);ct=ct+1) begin
            jbit(packet[ct/8][ct%8],sample);received[ct/8][ct%8]=sample;
        end
        shift=0;update=1;jbit(0,sample);update=0;sel=0;
        for(i=0;i<259;i=i+1) read_bytes[i]=reverse_byte((received[i+3]&8'hfe)>>1)|(received[i+4]&1);
        #1000;transactions=transactions+1;
    endtask
    initial begin #20000000; $fatal(1,"Simulation timeout"); end
endmodule

// Minimal JEDEC 20BA18 command fixture, not a full Micron electrical model.
// Only one test page is stored; 24-bit addresses/64KiB erase selection checked.
module helper_flash_model(input wire csn,sck,mosi,output reg miso=1);
    reg[7:0] page[0:255];
    reg[7:0] command=0,shift_in=0,out_byte=8'hff;
    reg[23:0] address=0;
    reg wel=0;
    integer bits=0,bytes_seen=0,read_index=0,i;
    reg[7:0] incoming;
    initial for(i=0;i<256;i=i+1) page[i]=8'hff;
    always @(negedge csn) begin
        bits=0;bytes_seen=0;read_index=0;command=0;address=0;shift_in=0;out_byte=8'hff;miso=1;
    end
    always @(posedge sck) if(!csn) begin
        shift_in={shift_in[6:0],mosi};bits=bits+1;
        if(bits%8==0) begin
            incoming=shift_in;
            if(bytes_seen==0) command=incoming;
            else if(command==8'h02 || command==8'h03 || command==8'hd8) begin
                if(bytes_seen<=3) address={address[15:0],incoming};
                else if(command==8'h02 && wel && address[23:8]==16'h0123) begin
                    page[(address[7:0]+bytes_seen-4)&255]=page[(address[7:0]+bytes_seen-4)&255]&incoming;
                end
            end
            bytes_seen=bytes_seen+1;
        end
    end
    always @(negedge sck) if(!csn) begin
        if(bits%8==0) begin
            if(command==8'h9f && bytes_seen>=1) begin
                case(bytes_seen-1)
                    0:out_byte=8'h20;1:out_byte=8'hba;2:out_byte=8'h18;default:out_byte=8'hff;
                endcase
            end else if(command==8'h05 && bytes_seen>=1) out_byte=wel?2:0;
            else if(command==8'h03 && bytes_seen>=4 && address[23:8]==16'h0123)
                out_byte=page[(address[7:0]+bytes_seen-4)&255];
            else out_byte=8'hff;
        end
        miso=out_byte[7-(bits%8)];
    end
    always @(posedge csn) begin
        if(command==8'h06) wel=1;
        if(command==8'h02) wel=0;
        if(command==8'hd8 && wel) begin
            if(address!==24'h010000) $fatal(1,"Sector erase address");
            for(i=0;i<256;i=i+1) page[i]=8'hff;
            wel=0;
        end
    end
endmodule
