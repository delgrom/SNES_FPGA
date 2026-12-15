// SPDX-License-Identifier: GPL-3.0-or-later
module msu1_audio_stream #(
    parameter integer CLOCK_HZ = 21477000,
    parameter integer BUFFER_BITS = 11,
    parameter integer DATA_BUFFER_BITS = 14
) (
    input  wire        clk,
    input  wire        reset,
    input  wire        spi_sck,
    input  wire        spi_ss2,
    input  wire        spi_di,
    inout  wire        spi_do,

    input  wire        spi_ss4,
    output reg         enabled = 0,
    output reg         video_enabled = 0,
    input  wire [31:0] data_position,
    input  wire        data_seek,
    input  wire        data_read_next,
    output wire        data_ack,
    output wire [7:0]  data_out,
    input  wire [15:0] track,
    input  wire        track_request,
    output reg         track_mounting = 0,
    output reg         track_missing = 0,
    input  wire [7:0]  volume,
    input  wire        repeat_track,
    input  wire        playing,
    output reg         audio_stop = 0,

    input  wire signed [15:0] snes_l,
    input  wire signed [15:0] snes_r,
    output wire        [15:0] mixed_l,
    output wire        [15:0] mixed_r
);

localparam [7:0] STATUS = 8'h70, CONTROL = 8'h71, PCM = 8'h72, DATA = 8'h74;
localparam [7:0] DISABLE = 0, ENABLE = 1, BEGIN_TRACK = 2, READY = 3,
                 MISSING = 4, END_TRACK = 5, CONTINUE_TRACK = 6, ENABLE_VIDEO = 7, ENABLE_RECOVERY = 13;

// SS2, MSB first. STATUS has one turnaround byte and fourteen base response bytes and six recovery bytes.
// CONTROL has a command byte and a little-endian track number. PCM carries
// signed little-endian stereo frames, with the left sample first.
reg [7:0] spi_command;
reg [2:0] bit_index;
reg [12:0] byte_index;
reg [6:0] shift_byte;
wire [7:0] incoming = {shift_byte, spi_di};

always @(posedge spi_sck or posedge spi_ss2) begin
    if (spi_ss2) begin
        bit_index <= 0;
        byte_index <= 0;
    end else begin
        bit_index <= bit_index + 1'b1;
        if (&bit_index) byte_index <= byte_index + 1'b1;
    end
end

reg status_toggle = 0, control_toggle = 0, sample_toggle = 0;
reg data_toggle = 0;
reg [7:0] buffered_byte;
reg [23:0] spi_control;
reg [31:0] spi_sample;

always @(posedge spi_sck) begin
    if (!spi_ss2) begin
        shift_byte <= incoming[6:0];
        if (&bit_index) begin
            if (byte_index == 0) begin
                spi_command <= incoming;
                if (incoming == STATUS) status_toggle <= ~status_toggle;
            end else if (spi_command == CONTROL && byte_index <= 3) begin
                spi_control <= {incoming, spi_control[23:8]};
                if (byte_index == 3) control_toggle <= ~control_toggle;
            end else if (spi_command == DATA) begin
                data_toggle <= ~data_toggle;
                buffered_byte <= incoming;
            end else if (spi_command == PCM) begin
                spi_sample <= {incoming, spi_sample[31:8]};
                if (byte_index[1:0] == 0) sample_toggle <= ~sample_toggle;
            end
        end
    end
end

// The SPI shift registers change every byte. Latch completed transactions
// separately so the data stays stable across the toggle synchronizers.
reg [23:0] control_message;
reg [31:0] sample_message;

always @(posedge spi_sck) begin
    if (!spi_ss2 && (&bit_index)) begin
        if (spi_command == CONTROL && byte_index == 3)
            control_message <= {incoming, spi_control[23:8]};
        if (spi_command == PCM && byte_index != 0 && byte_index[1:0] == 0)
            sample_message <= {incoming, spi_sample[31:8]};
    end
end

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
reg [1:0] status_sync = 0, control_sync = 0, sample_sync = 0;
reg status_previous = 0, control_previous = 0, sample_previous = 0;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
reg [1:0] data_sync = 0;
reg data_previous = 0;
reg [159:0] status_reply = 0;
reg recovery = 0;
wire [7:0] data_flags;
wire [15:0] data_generation, data_free, data_capacity, data_late, data_verified;
wire [31:0] data_address;
wire video_ack;
reg [7:0] reply_byte;

always @* begin
    case (byte_index)
        2: reply_byte = status_reply[7:0];
        3: reply_byte = status_reply[15:8];
        4: reply_byte = status_reply[23:16];
        5: reply_byte = status_reply[31:24];
        6: reply_byte = status_reply[39:32];
        7: reply_byte = status_reply[47:40];
        8: reply_byte = status_reply[55:48];
        9: reply_byte = status_reply[63:56];
        10: reply_byte = status_reply[71:64];
        11: reply_byte = status_reply[79:72];
        12: reply_byte = status_reply[87:80];
        13: reply_byte = status_reply[95:88];
        14: reply_byte = status_reply[103:96];
        15: reply_byte = status_reply[111:104];
        16: reply_byte = status_reply[119:112];
        17: reply_byte = status_reply[127:120];
        18: reply_byte = status_reply[135:128];
        19: reply_byte = status_reply[143:136];
        20: reply_byte = status_reply[151:144];
        21: reply_byte = status_reply[159:152];
        default: reply_byte = 0;
    endcase
end

reg reply_bit;
always @(negedge spi_sck)
    reply_bit <= reply_byte[3'd7 - bit_index];

assign spi_do = !spi_ss2 && spi_command == STATUS && byte_index != 0 ?
                reply_bit : 1'bz;

reg [31:0] samples [0:(1 << BUFFER_BITS)-1];
reg [BUFFER_BITS:0] read_pos = 0, write_pos = 0;
wire [BUFFER_BITS:0] used = write_pos - read_pos;
localparam [15:0] CAPACITY = 16'd1 << BUFFER_BITS;
wire [15:0] free_samples = CAPACITY - {{(15-BUFFER_BITS){1'b0}}, used};
wire empty = read_pos == write_pos;
reg stream_open = 0, end_of_track = 0, finished = 0;
reg request_previous = 0;
reg [15:0] requested_track = 0;
wire new_track = track_request && (!request_previous || requested_track != track);

wire control_valid = control_sync[1] != control_previous;
wire [7:0] command = control_message[7:0];
wire track_matches = enabled && control_message[23:8] == track;
wire configure = control_valid &&
                 (command == ENABLE || command == ENABLE_VIDEO ||
                  command == ENABLE_RECOVERY || command == DISABLE);
assign data_ack = video_enabled ? video_ack : data_seek;

msu1_data_stream #(.BUFFER_BITS(DATA_BUFFER_BITS)) data_stream (
    .clk(clk),
    .reset(reset || configure),
    .enabled(video_enabled),
    .recovery(recovery),
    .position(data_position),
    .seek(data_seek),
    .read_next(data_read_next),
    .seek_ack(video_ack),
    .data_out(data_out),
    .flags(data_flags),
    .generation(data_generation),
    .seek_address(data_address),
    .free_bytes(data_free),
    .capacity(data_capacity),
    .late_count(data_late),
    .verified_bytes(data_verified),
    .control_valid(control_valid),
    .command(command),
    .control_generation(control_message[23:8]),
    .buffered_strobe(data_sync[1] != data_previous),
    .buffered_byte(buffered_byte),
    .spi_sck(spi_sck),
    .spi_ss4(spi_ss4),
    .spi_miso(spi_do)
);
wire begin_track = control_valid && command == BEGIN_TRACK && track_matches && track_request;
wire write_frame = sample_sync[1] != sample_previous && stream_open && free_samples != 0;

localparam integer PHASE_BITS = $clog2(CLOCK_HZ);
localparam [PHASE_BITS-1:0] SAMPLE_RATE = 44100;
localparam [PHASE_BITS-1:0] SAMPLE_WRAP = CLOCK_HZ - 44100;
reg [PHASE_BITS-1:0] phase = 0;
wire sample_tick = phase >= SAMPLE_WRAP;
reg signed [15:0] pcm_l = 0, pcm_r = 0;
wire read_frame = sample_tick && playing && !track_request && !empty &&
                  !reset && !configure && !new_track && !begin_track && !track_missing;

always @(posedge clk) begin
    status_sync <= {status_sync[0], status_toggle};
    control_sync <= {control_sync[0], control_toggle};
    sample_sync <= {sample_sync[0], sample_toggle};
    status_previous <= status_sync[1];
    control_previous <= control_sync[1];
    sample_previous <= sample_sync[1];
    data_sync <= {data_sync[0], data_toggle};
    data_previous <= data_sync[1];
    if (status_sync[1] != status_previous)
        status_reply <= {data_verified, data_late, data_capacity, data_free, data_address, data_generation, data_flags,
                         free_samples, track, 2'b0, track_missing, playing,
                         finished, stream_open, repeat_track, track_request && enabled};

    request_previous <= track_request;
    requested_track <= track;
    track_mounting <= 0;
    audio_stop <= 0;
    if (configure) begin
        enabled <= command != DISABLE;
        video_enabled <= command == ENABLE_VIDEO || command == ENABLE_RECOVERY;
        recovery <= command == ENABLE_RECOVERY;
    end

    if (sample_tick) phase <= phase - SAMPLE_WRAP;
    else phase <= phase + SAMPLE_RATE;

    if (write_frame) samples[write_pos[BUFFER_BITS-1:0]] <= sample_message;
    if (read_frame)
        {pcm_r, pcm_l} <= samples[read_pos[BUFFER_BITS-1:0]];

    if (reset || configure || new_track || begin_track) begin
        read_pos <= 0;
        write_pos <= 0;
        stream_open <= begin_track && !reset && !configure;
        end_of_track <= 0;
        finished <= 0;
        track_missing <= 0;
    end else begin
        if (write_frame) write_pos <= write_pos + 1'b1;
        if (read_frame) read_pos <= read_pos + 1'b1;

        if (sample_tick && playing && !track_request && empty &&
            end_of_track && !repeat_track && !finished) begin
            audio_stop <= 1;
            finished <= 1;
        end
        if (control_valid && track_matches) begin
            case (command)
                READY: if (stream_open && track_request) track_mounting <= 1;
                MISSING: begin
                    stream_open <= 0;
                    track_missing <= 1;
                    track_mounting <= track_request;
                    audio_stop <= 1;
                end
                END_TRACK: end_of_track <= 1;
                CONTINUE_TRACK: begin
                    end_of_track <= 0;
                    finished <= 0;
                end
                default: ;
            endcase
        end
    end
end

// The BRAM output is held between ticks. When the FIFO underruns, output
// silence starting on the next sample tick instead of repeating a DC level.
reg pcm_valid = 0;
always @(posedge clk) begin
    if (reset || configure || new_track || begin_track || !playing || track_request)
        pcm_valid <= 0;
    else if (sample_tick)
        pcm_valid <= read_frame;
end

wire signed [8:0] gain = {1'b0, volume};
wire signed [24:0] scaled_l = pcm_l * gain;
wire signed [24:0] scaled_r = pcm_r * gain;
wire mix_pcm = enabled && playing && pcm_valid && !track_request && !track_missing;
assign mixed_l = mix_pcm ? saturating_add(snes_l, scaled_l[23:8]) : snes_l;
assign mixed_r = mix_pcm ? saturating_add(snes_r, scaled_r[23:8]) : snes_r;

function automatic [15:0] saturating_add(input signed [15:0] a, input signed [15:0] b);
    reg signed [16:0] sum;
    begin
        sum = a + b;
        if (sum > 17'sd32767) saturating_add = 16'h7fff;
        else if (sum < -17'sd32768) saturating_add = 16'h8000;
        else saturating_add = sum[15:0];
    end
endfunction

endmodule
