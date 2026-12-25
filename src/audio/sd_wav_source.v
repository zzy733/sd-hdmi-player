`timescale 1ns/1ps

module sd_wav_source #(parameter FIFO_AW=10)(
 input wire clk,rst_n,card_ready,
 output wire sd_start,output wire [31:0] sd_sector,output wire [15:0] sd_count,
 input wire sd_done,sd_fail,sd_valid,input wire [7:0] sd_data,
 output wire [31:0] pcm_data,output wire pcm_valid,input wire pcm_ready,
 output reg [3:0] error,output wire [3:0] debug_state
);
 localparam WAIT=0,FIND=1,FOUND=2,PREP=3,READ=4,DRAIN=5,RETRY=6;
 reg [3:0] state;
 reg find_start,read_start,flush,parser_start,parser_reset,reader_reset;
 reg read_finished,parser_finished;
 reg [31:0] length;
 reg [24:0] timer;
 wire find_done,find_ok,hdr_valid,rd_done,rd_fail,rd_busy,rd_en;
 wire [31:0] file_size;
 wire [7:0] rd_byte,fifo_byte;
 wire [FIFO_AW:0] level;
 wire [15:0] free_bytes=(1<<FIFO_AW)-level;
 wire fifo_valid,parser_ready,parser_busy,parser_done;
 wire [3:0] parser_error;
 wire signed [15:0] left,right;
 assign pcm_data={left,right};
 assign debug_state=state;
 sd_file_lite #(.RAW_STREAM(1),.BURST_MAX(1),.FIFO_AW(FIFO_AW)) files(
  .clk(clk),.rst_n(rst_n && !reader_reset),.find_start(find_start),.find_name({"AUDIO   ","WAV"}),
  .find_done(find_done),.find_ok(find_ok),.file_size(file_size),.hdr_valid(hdr_valid),
  .tbl_start(1'b0),.tbl_idx(16'd0),.rd_start(read_start),.rd_off(32'd0),.rd_len(length),
  .rd_byte_rdy(free_bytes>=512),.fifo_free(free_bytes),.rd_busy(rd_busy),.rd_done(rd_done),.rd_fail(rd_fail),
  .rd_byte(rd_byte),.rd_byte_en(rd_en),.sd_rd_start(sd_start),.sd_rd_sector(sd_sector),.sd_rd_count(sd_count),
  .sd_rd_done(sd_done),.sd_rd_fail(sd_fail),.sd_rd_valid(sd_valid),.sd_rd_data(sd_data));
 byte_fifo #(.AW(FIFO_AW)) bytes(.clk(clk),.rst_n(rst_n),.flush(flush),.in_byte(rd_byte),.in_valid(rd_en),
  .in_ready(),.out_byte(fifo_byte),.out_valid(fifo_valid),
  .out_ready(state==DRAIN || parser_finished || parser_ready),.level(level),.near_full());
 wav_pcm_parser parser(.clk(clk),.rst_n(rst_n && !parser_reset),.start(parser_start),
  .byte_data(fifo_byte),.byte_valid(fifo_valid && state==READ && !parser_finished),
  .byte_ready(parser_ready),.stream_end(read_finished && level==0 && !fifo_valid),
  .sample_valid(pcm_valid),.sample_ready(pcm_ready),.left(left),.right(right),.mono(),.sample_count(),
  .busy(parser_busy),.done(parser_done),.error(parser_error));
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=WAIT;find_start<=0;read_start<=0;flush<=1;parser_start<=0;
   parser_reset<=1;reader_reset<=0;read_finished<=0;parser_finished<=0;length<=0;timer<=0;error<=0;end
  else begin
   find_start<=0;read_start<=0;flush<=0;parser_start<=0;parser_reset<=0;reader_reset<=0;
   case(state)
   WAIT:if(card_ready)state<=FIND;
   FIND:begin find_start<=1;state<=FOUND;end
   FOUND:if(find_done)begin
    if(find_ok && hdr_valid && file_size>=44)begin length<=file_size;state<=PREP;flush<=1;parser_reset<=1;end
    else begin error<=1;state<=RETRY;timer<=0;end
   end
   PREP:begin read_start<=1;parser_start<=1;read_finished<=0;parser_finished<=0;error<=0;state<=READ;end
   READ:begin
    if(rd_done)begin read_finished<=1;if(rd_fail)begin error<=2;parser_reset<=1;state<=DRAIN;end end
    if(parser_done)begin parser_finished<=1;if(parser_error!=0)error<=parser_error+4;end
    if((read_finished || rd_done) && (parser_finished || parser_done) && !rd_busy)begin
     state<=DRAIN;parser_reset<=1;
    end
   end
   DRAIN:if(!rd_busy && level==0 && !fifo_valid)begin

    flush<=1;parser_reset<=1;state<=PREP;
   end
   RETRY:if(timer==24000000)begin timer<=0;reader_reset<=1;state<=WAIT;end else timer<=timer+1'b1;
   default:state<=WAIT;
   endcase
  end
 end
endmodule
