`timescale 1ns/1ps

module wav_pcm_parser(
    input wire clk,rst_n,start,
    input wire [7:0] byte_data,
    input wire byte_valid,stream_end,
    output wire byte_ready,
    output reg sample_valid,
    input wire sample_ready,
    output reg signed [15:0] left,right,
    output wire signed [15:0] mono,
    output reg [31:0] sample_count,
    output reg busy,done,
    output reg [3:0] error
);
    localparam RIFF=0,CHUNK=1,FMT=2,SKIP=3,PAD=4,DATA=5,FINISH=6;
    reg [2:0] state;
    reg [4:0] position;
    reg [31:0] magic,wave_magic,chunk_id,chunk_length,remaining,sample_rate;
    reg [15:0] format,channels,bits;
    reg format_seen,pad_needed;
    reg [1:0] pcm_phase;
    reg [7:0] lo;
    reg signed [15:0] pending_left;
    wire accept=byte_valid && byte_ready;
    assign byte_ready=busy && state!=FINISH && !sample_valid;
    wire signed [16:0] average=$signed({left[15],left})+$signed({right[15],right});
    assign mono=average>>>1;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin
            state<=RIFF;position<=0;magic<=0;wave_magic<=0;chunk_id<=0;chunk_length<=0;
            remaining<=0;sample_rate<=0;format<=0;channels<=0;bits<=0;format_seen<=0;
            pad_needed<=0;pcm_phase<=0;lo<=0;pending_left<=0;left<=0;right<=0;
            sample_valid<=0;sample_count<=0;busy<=0;done<=0;error<=0;
        end else begin
            done<=0;
            if(sample_valid && sample_ready)begin sample_valid<=0;sample_count<=sample_count+1'b1;end
            if(start && !busy)begin
                state<=RIFF;position<=0;magic<=0;wave_magic<=0;chunk_id<=0;chunk_length<=0;
                remaining<=0;sample_rate<=0;format<=0;channels<=0;bits<=0;format_seen<=0;
                pad_needed<=0;pcm_phase<=0;sample_valid<=0;sample_count<=0;busy<=1;error<=0;
            end
            if(busy && state==FINISH && !sample_valid)begin busy<=0;done<=1;end
            if(accept)begin
                case(state)
                RIFF:begin
                    position<=position+1'b1;
                    if(position<4)magic<={byte_data,magic[31:8]};
                    if(position>=8)wave_magic<={byte_data,wave_magic[31:8]};
                    if(position==11)begin
                        if(magic!=32'h46464952 || {byte_data,wave_magic[31:8]}!=32'h45564157)begin error<=1;state<=FINISH;end
                        else begin position<=0;chunk_id<=0;chunk_length<=0;state<=CHUNK;end
                    end
                end
                CHUNK:begin
                    position<=position+1'b1;
                    if(position<4)chunk_id<={byte_data,chunk_id[31:8]};
                    else chunk_length<={byte_data,chunk_length[31:8]};
                    if(position==7)begin
                        remaining<={byte_data,chunk_length[31:8]};
                        pad_needed<=chunk_length[8];position<=0;
                        if(chunk_id==32'h20746d66)begin
                            if({byte_data,chunk_length[31:8]}<16)begin error<=2;state<=FINISH;end
                            else begin format<=0;channels<=0;bits<=0;sample_rate<=0;state<=FMT;end
                        end else if(chunk_id==32'h61746164)begin
                            if(!format_seen || format!=1 || (channels!=1 && channels!=2) || bits!=16 || sample_rate!=48000 ||
                               {byte_data,chunk_length[31:8]}==0 || (channels==1 && chunk_length[8]) || (channels==2 && chunk_length[9:8]!=0))begin error<=3;state<=FINISH;end
                            else begin pcm_phase<=0;state<=DATA;end
                        end else if({byte_data,chunk_length[31:8]}==0)begin chunk_id<=0;chunk_length<=0;state<=CHUNK;end
                        else state<=SKIP;
                    end
                end
                FMT:begin
                    remaining<=remaining-1'b1;
                    if(position<16)position<=position+1'b1;
                    case(position)
                    0:format[7:0]<=byte_data;1:format[15:8]<=byte_data;
                    2:channels[7:0]<=byte_data;3:channels[15:8]<=byte_data;
                    4:sample_rate[7:0]<=byte_data;5:sample_rate[15:8]<=byte_data;
                    6:sample_rate[23:16]<=byte_data;7:sample_rate[31:24]<=byte_data;
                    14:bits[7:0]<=byte_data;15:bits[15:8]<=byte_data;
                    default:;
                    endcase
                    if(remaining==1)begin
                        format_seen<=1;position<=0;chunk_id<=0;chunk_length<=0;state<=pad_needed?PAD:CHUNK;
                    end
                end
                SKIP:begin
                    remaining<=remaining-1'b1;
                    if(remaining==1)begin position<=0;chunk_id<=0;chunk_length<=0;state<=pad_needed?PAD:CHUNK;end
                end
                PAD:begin state<=CHUNK;position<=0;chunk_id<=0;chunk_length<=0;end
                DATA:begin
                    remaining<=remaining-1'b1;
                    case(pcm_phase)
                    0,2:lo<=byte_data;
                    1:begin
                        if(channels==1)begin left<={byte_data,lo};right<={byte_data,lo};sample_valid<=1;end
                        else pending_left<={byte_data,lo};
                    end
                    3:begin left<=pending_left;right<={byte_data,lo};sample_valid<=1;end
                    endcase
                    pcm_phase<=(channels==1 && pcm_phase==1)?0:pcm_phase+1'b1;
                    if(remaining==1)state<=FINISH;
                end
                default:;
                endcase
            end
            if(stream_end && busy && state!=FINISH && !accept && !sample_valid)begin error<=4;state<=FINISH;end
        end
    end
endmodule
