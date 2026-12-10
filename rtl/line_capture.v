
module line_capture #(
    parameter COLS=32,
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire start,
    input wire cancel,
    input wire [XW:0] width,
    input wire [YW:0] height,
    input wire [7:0] threshold,
    input wire pixel_valid,
    output wire pixel_ready,
    input wire [7:0] pixel,
    input wire pixel_line_end,
    input wire pixel_page_end,
    output wire [XW-1:0] cal_col,
    input wire [7:0] cal_dark,
    input wire [7:0] cal_white,
    input wire        cal_active_bank,
    input wire [15:0] cal_generation,
    output reg        row_bank,
    output wire [YW-1:0] live_row,
    output reg        row_has_pixels,
    output wire       boundary_event,
    output reg [15:0] row_generation,
    output reg row_valid,
    input wire row_ready,
    output reg [COLS-1:0] row_bits,
    output reg [YW-1:0] row_number,
    output reg [XW:0] row_low_clip,
    output reg [XW:0] row_high_clip,
    output reg row_last,
    output reg error_valid,
    output reg [3:0] error_code,
    output reg [XW-1:0] error_col,
    output reg [YW-1:0] error_row,
    output reg active,
    output reg exhausted
);
    reg [XW-1:0] x;
    reg [YW-1:0] y;
    reg [COLS-1:0] bits;
    reg [XW:0] low_clip;
    reg [XW:0] high_clip;
    reg [XW:0] active_width;
    reg [YW:0] active_height;
    reg [7:0] active_threshold;
    wire expected_line_end = {1'b0,x} + 1'b1 == active_width;
    wire expected_page_end = expected_line_end && {1'b0,y} + 1'b1 == active_height;
    wire ink;
    wire clipped_low;
    wire clipped_high;
    wire [7:0] relative;
    reg [COLS-1:0] next_bits;
    reg [15:0] row_gen;   // generation tag frozen for the row being received

    classifier normalize(
        .raw(pixel), .dark(cal_dark), .white(cal_white),
        .threshold(active_threshold), .ink(ink),
        .clipped_low(clipped_low), .clipped_high(clipped_high),
        .relative(relative)
    );

    assign cal_col = x;
    assign live_row = y;
    // Combinational view of the successful row-end acceptance: the exact edge
    // on which row y finishes and the boundary to row y+1 is crossed.
    wire pixel_fire = pixel_valid && pixel_ready;
    wire markers_match = (pixel_line_end == expected_line_end) &&
                         (pixel_page_end == expected_page_end);
    assign boundary_event = active && pixel_fire && expected_line_end && markers_match;
    assign pixel_ready = active && !row_valid && !cancel;

    always @* begin
        next_bits = bits;
        next_bits[x] = ink;
    end

    always @(posedge clk) begin
        if (rst) begin
            active <= 0;
            exhausted <= 0;
            x <= 0;
            y <= 0;
            bits <= 0;
            low_clip <= 0;
            high_clip <= 0;
            active_width <= 0;
            active_height <= 0;
            active_threshold <= 0;
            row_valid <= 0;
            row_bits <= 0;
            row_number <= 0;
            row_low_clip <= 0;
            row_high_clip <= 0;
            row_last <= 0;
            error_valid <= 0;
            error_code <= 0;
            error_col <= 0;
            error_row <= 0;
            row_bank <= 1'b0;
            row_gen <= 16'd0;
            row_generation <= 16'd0;
            row_has_pixels <= 1'b0;
        end else begin
            error_valid <= 0;
            exhausted <= 0;
            if (row_valid && row_ready) begin
                row_valid <= 0;
                // The completed row has been handed to the segment stage.  Freeze
                // the calibration context for the next row from the settled
                // calibration state (a boundary commit at the preceding row-end
                // edge has already updated the active bank/generation).
                row_bank <= cal_active_bank;
                row_gen <= cal_generation;
            end
            if (cancel) begin
                active <= 0;
                row_valid <= 0;
                bits <= 0;
                x <= 0;
                low_clip <= 0;
                high_clip <= 0;
                row_has_pixels <= 1'b0;
            end else if (start) begin
                x <= 0;
                y <= 0;
                bits <= 0;
                low_clip <= 0;
                high_clip <= 0;
                active_width <= width;
                active_height <= height;
                active_threshold <= threshold;
                active <= 1;
                row_valid <= 0;
                row_has_pixels <= 1'b0;
                // Row 0 freezes the calibration that is active at page start.
                row_bank <= cal_active_bank;
                row_gen <= cal_generation;
            end else if (pixel_valid && pixel_ready) begin
                if (pixel_line_end != expected_line_end || pixel_page_end != expected_page_end) begin
                    active <= 0;
                    error_valid <= 1;
                    error_col <= x;
                    error_row <= y;
                    error_code <= pixel_line_end != expected_line_end ? 4'd1 : 4'd2;
                end else if (expected_line_end) begin
                    row_valid <= 1;
                    row_bits <= next_bits;
                    row_number <= y;
                    row_generation <= row_gen;
                    row_low_clip <= low_clip + clipped_low;
                    row_high_clip <= high_clip + clipped_high;
                    row_last <= expected_page_end;
                    bits <= 0;
                    low_clip <= 0;
                    high_clip <= 0;
                    x <= 0;
                    row_has_pixels <= 1'b0;
                    if (expected_page_end) begin
                        active <= 0;
                        exhausted <= 1;
                    end else begin
                        y <= y + 1'b1;
                    end
                end else begin
                    bits <= next_bits;
                    low_clip <= low_clip + clipped_low;
                    high_clip <= high_clip + clipped_high;
                    x <= x + 1'b1;
                    row_has_pixels <= 1'b1;
                end
            end
        end
    end
endmodule
