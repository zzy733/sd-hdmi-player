`timescale 1ns/1ps

module slideshow_fade(input wire clk,rst_n,frame_tick,request,next_ready,
 input wire [1:0] speed,output reg [8:0] gain,output reg [1:0] state,
 output wire busy,swap_req);
 localparam IDLE=0,OUT=1,WAIT_NEW=2,IN=3;
 reg pending;
 reg [3:0] step;
 assign busy=(state!=IDLE)||pending;
 assign swap_req=frame_tick && next_ready &&
  ((state==OUT && gain<=step) || state==WAIT_NEW);
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=IDLE;gain<=256;pending<=0;step<=4;end
  else begin
   if(request && !busy)pending<=1;
   if(frame_tick)case(state)
    IDLE:begin
     gain<=256;
     if(request || pending)begin
      state<=OUT;pending<=0;step<=speed==0?8:speed==1?4:2;
     end
    end
    OUT:if(gain<=step)begin gain<=0;state<=next_ready?IN:WAIT_NEW;end
        else gain<=gain-step;
    WAIT_NEW:if(next_ready)state<=IN;
    IN:if(gain>=256-step)begin gain<=256;state<=IDLE;end
       else gain<=gain+step;
   endcase
  end
 end
endmodule
