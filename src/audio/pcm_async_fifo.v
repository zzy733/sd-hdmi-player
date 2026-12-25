`timescale 1ns/1ps

module pcm_async_fifo #(parameter AW=11)(
 input wire wr_clk,rd_clk,rst_n,
 input wire [31:0] in_data,input wire in_valid,output wire in_ready,
 output wire [31:0] out_data,output wire out_valid,input wire out_ready,
 output wire [AW:0] write_level,
 output wire read_empty
);
 (* ram_style="block",syn_ramstyle="block_ram" *) reg [31:0] mem[0:(1<<AW)-1];
 reg [AW:0] wb,rb,wg,rg;
 (* async_reg="true" *) reg [AW:0] rg1,rg2,wg1,wg2;
 function [AW:0] ungray;input [AW:0] g;integer k;begin
   ungray[AW]=g[AW];for(k=AW-1;k>=0;k=k-1)ungray[k]=ungray[k+1]^g[k];
 end endfunction
 wire full=(wg=={~rg2[AW:AW-1],rg2[AW-2:0]});
 wire empty=(rg==wg2);
 assign read_empty=empty;
 reg [31:0] read_q;
 reg [AW:0] read_address_d;
 reg empty_d;
 assign in_ready=!full;
 assign write_level=wb-ungray(rg2);
 assign out_valid=!empty && !empty_d && read_address_d==rb;
 assign out_data=read_q;
 wire pop=out_valid && out_ready;
 wire [AW:0] rb_next=rb+1'b1,wb_next=wb+1'b1;
 always @(posedge wr_clk)if(in_valid && in_ready)mem[wb[AW-1:0]]<=in_data;
 always @(posedge rd_clk)begin read_q<=mem[rb[AW-1:0]];read_address_d<=rb;empty_d<=empty;end
 always @(posedge wr_clk or negedge rst_n)begin
   if(!rst_n)begin wb<=0;wg<=0;rg1<=0;rg2<=0;end
   else begin rg1<=rg;rg2<=rg1;if(in_valid && in_ready)begin wb<=wb_next;wg<=(wb_next>>1)^wb_next;end end
 end
 always @(posedge rd_clk or negedge rst_n)begin
   if(!rst_n)begin rb<=0;rg<=0;wg1<=0;wg2<=0;end
   else begin wg1<=wg;wg2<=wg1;if(pop)begin rb<=rb_next;rg<=(rb_next>>1)^rb_next;end end
 end
endmodule
