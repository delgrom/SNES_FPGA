// SPDX-License-Identifier: GPL-3.0-or-later
module msu1_data_stream #(
    parameter integer BUFFER_BITS = 14
) (
    input  wire        clk,
    input  wire        reset,
    input  wire        enabled,
    input  wire        recovery,
    input  wire [31:0] position,
    input  wire        seek,
    input  wire        read_next,
    output reg         seek_ack = 0,
    output wire [7:0]  data_out,
    output wire [7:0]  flags,
    output reg  [15:0] generation = 0,
    output reg  [31:0] seek_address = 0,
    output wire [15:0] free_bytes,
    output wire [15:0] capacity,
    output reg  [15:0] late_count = 0,
    output reg  [15:0] verified_bytes = 0,

    input  wire        control_valid,
    input  wire [7:0]  command,
    input  wire [15:0] control_generation,
    input  wire        buffered_strobe,
    input  wire [7:0]  buffered_byte,
    input  wire        spi_sck,
    input  wire        spi_ss4,
    input  wire        spi_miso
);

localparam [7:0] DATA_BEGIN = 8, DATA_READY = 9, DATA_EOF = 10,
                 DATA_DIRECT_ON = 11, DATA_DIRECT_OFF = 12,
                 DATA_COMMIT = 14, DATA_ABORT = 15, DATA_ERROR = 16;
localparam [15:0] LEGACY_CAPACITY = 16'd16384;
assign capacity = recovery ? 16'd1 << BUFFER_BITS : LEGACY_CAPACITY;

reg [7:0] memory [0:(1 << BUFFER_BITS)-1];
reg [31:0] producer = 0, previous_position = 0;
reg previous_seek = 0, waiting = 0, open = 0, eof = 0;
reg direct = 0, io_error = 0, resync_pending = 0, late = 0;
reg resync_armed = 0;
reg [15:0] staged_bytes = 0;
reg invalid_sector = 0;
wire [31:0] ahead = producer - position;
wire in_range = ahead != 0 && ahead <= {16'd0, capacity};
assign free_bytes = ahead[31] ? capacity :
                    ahead <= {16'd0, capacity} ? capacity - ahead[15:0] : 16'd0;
assign flags = {3'b0, io_error, invalid_sector, eof, waiting,
                enabled && (waiting || open || resync_pending)};

wire new_seek = seek && (!previous_seek || position != previous_position);
// A forward seek into already-prefetched bytes keeps the same file cursor.
wire [31:0] forward_distance = position - previous_position;
wire cached_seek = open && !waiting && in_range &&
                   forward_distance <= {16'd0, capacity};
wire valid_command = enabled && control_valid && control_generation == generation;
wire underrun = recovery && open && !waiting && !eof && !io_error &&
                read_next && ahead[31];
// Skip ahead when there is a full burst to discard. Do not interrupt a
// direct transaction. The new generation tells the ARM to seek again.
wire [31:0] behind = position - producer;
wire resync = underrun && resync_armed && !direct && staged_bytes == 0 &&
              behind >= 32'd4096;

// In recovery mode SS4 carries exactly 512 data bytes and two CRC bytes.
// Compute the SD CRC16 (polynomial 0x1021, initial value zero) on the wire.
reg [12:0] direct_bits;
reg [15:0] crc;
wire [15:0] next_crc = {crc[14:0], 1'b0} ^
                       ((crc[15] ^ spi_miso) ? 16'h1021 : 16'h0000);
reg [6:0] direct_shift;
reg [7:0] direct_byte;
reg direct_toggle = 0, crc_toggle = 0, crc_ok;

always @(posedge spi_sck or posedge spi_ss4) begin
    if (spi_ss4) begin
        direct_bits <= 0;
        crc <= 0;
    end else if (direct_bits < 13'd4112) begin
        direct_bits <= direct_bits + 1'b1;
        crc <= next_crc;
    end
end

always @(posedge spi_sck) begin
    if (!spi_ss4) begin
        direct_shift <= {direct_shift[5:0], spi_miso};
        if (!direct_bits[12] && direct_bits[2:0] == 3'd7) begin
            direct_byte <= {direct_shift, spi_miso};
            direct_toggle <= ~direct_toggle;
        end
        if (direct_bits == 13'd4111) begin
            crc_ok <= next_crc == 0;
            crc_toggle <= ~crc_toggle;
        end
    end
end

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
reg [1:0] direct_sync = 0, crc_sync = 0;
reg direct_previous = 0, crc_previous = 0;
wire direct_strobe = direct && direct_sync[1] != direct_previous;
wire crc_strobe = direct && crc_sync[1] != crc_previous;
wire staging = recovery && direct;

wire write_byte = enabled && open && !eof && !io_error &&
                  (staging ? (direct_strobe && staged_bytes < capacity) :
                   (free_bytes != 0 && (buffered_strobe || direct_strobe)));
wire [BUFFER_BITS-1:0] write_index = producer[BUFFER_BITS-1:0] +
                                    (staging ? staged_bytes[BUFFER_BITS-1:0] : {BUFFER_BITS{1'b0}});
reg [7:0] head;
assign data_out = enabled && open && in_range ? head : 8'd0;

always @(posedge clk) begin
    direct_sync <= {direct_sync[0], direct_toggle};
    crc_sync <= {crc_sync[0], crc_toggle};
    direct_previous <= direct_sync[1];
    crc_previous <= crc_sync[1];
    head <= memory[position[BUFFER_BITS-1:0]];
    seek_ack <= 0;
    previous_position <= position;
    previous_seek <= seek;

    if (write_byte) memory[write_index] <= direct_strobe ? direct_byte : buffered_byte;

    if (in_range) late <= 0;
    if (underrun && !late) begin
        late <= 1;
        if (!(&late_count)) late_count <= late_count + 1'b1;
    end

    if (reset || !enabled) begin
        waiting <= 0;
        open <= 0;
        eof <= 0;
        io_error <= 0;
        resync_pending <= 0;
        resync_armed <= 0;
        direct <= 0;
        previous_seek <= 0;
        late <= 0;
        late_count <= 0;
        invalid_sector <= 0;
        staged_bytes <= 0;
        verified_bytes <= 0;
    end else if ((new_seek && !cached_seek) || resync) begin
        generation <= generation + 1'b1;
        // Keep the game pointer exact. A sector-aligned file cursor lets
        // SS4 immediately fetch the sector containing the requested byte.
        seek_address <= recovery ? {position[31:9], 9'd0} : position;
        producer <= recovery ? {position[31:9], 9'd0} : position;
        waiting <= new_seek;
        resync_pending <= !new_seek;
        resync_armed <= 0;
        open <= 0;
        eof <= 0;
        io_error <= 0;
        direct <= 0;
        invalid_sector <= 0;
        staged_bytes <= 0;
        verified_bytes <= 0;
    end else begin
        if (new_seek) seek_ack <= 1;
        if (write_byte) begin
            if (staging) staged_bytes <= staged_bytes + 1'b1;
            else begin
                producer <= producer + 1'b1;
                resync_armed <= 1;
            end
        end
        if (recovery && crc_strobe) begin
            if (crc_ok) verified_bytes <= verified_bytes + 16'd512;
            else invalid_sector <= 1;
        end
        if (valid_command) begin
            case (command)
                DATA_BEGIN: if (waiting || resync_pending) begin
                    open <= 1;
                    resync_pending <= 0;
                end
                DATA_READY: if (open && waiting) begin
                    waiting <= 0;
                    seek_ack <= 1;
                end
                DATA_EOF, DATA_ERROR: if (open) begin
                    eof <= command == DATA_EOF;
                    io_error <= command == DATA_ERROR;
                    if (waiting) seek_ack <= 1;
                    waiting <= 0;
                end
                DATA_DIRECT_ON: if (open) begin
                    direct <= 1;
                    staged_bytes <= 0;
                    verified_bytes <= 0;
                    invalid_sector <= 0;
                end
                DATA_DIRECT_OFF: direct <= 0;
                DATA_COMMIT: if (recovery && !direct && !invalid_sector &&
                                 staged_bytes == verified_bytes) begin
                    producer <= producer + {16'd0, verified_bytes};
                    resync_armed <= 1;
                    staged_bytes <= 0;
                    verified_bytes <= 0;
                end
                DATA_ABORT: begin
                    direct <= 0;
                    staged_bytes <= 0;
                    verified_bytes <= 0;
                    invalid_sector <= 0;
                end
                default: ;
            endcase
        end
    end
end

endmodule
