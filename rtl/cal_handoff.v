
// Row-boundary exposure-calibration handoff controller.
//
// The host first stages a complete (or still filling) 32-column calibration
// table through the normal cfg_begin/cfg_valid path; the table lands in the
// inactive calibration bank.  cfg_handoff then arms a descriptor that names
// the first row (zero based coordinate) which must be classified with the new
// table.  The switch is resolved exclusively at successful line boundaries
// observed from line_capture, so a row that has already accepted any pixel
// keeps using the bank it froze at its own start.
//
// If the staged table is not complete when the declared boundary is reached,
// the scan is never stalled: the descriptor stays pending and the handoff
// activates at the earliest later boundary at which cfg_complete is true.  The
// declared row and the actual activation row are both readable in status.  A
// descriptor still pending at the final row / page cancel expires.
//
// The module is pure synchronous control plus one combinational commit request
// consumed by calibration at the same boundary edge; it never participates in
// the pixel/record handshake and therefore cannot deadlock the pipeline.
module cal_handoff (
    input  wire        clk,
    input  wire        rst,
    input  wire        page_start,      // reader_scanner `opened` pulse
    // Host declaration command (single-cycle pulse; may be undriven in old TBs)
    input  wire        arm,
    input  wire [5:0]  arm_row,         // declared first row for the new calibration
    input  wire        page_running,    // page_session collecting (RUN state)
    input  wire [6:0]  page_height,      // requested page height, 1..64
    // Staging state from calibration
    input  wire        cfg_open,
    input  wire        cfg_complete,
    input  wire [15:0] generation,
    // Boundary observation from line_capture
    input  wire [5:0]  live_row,        // y register: coordinate of current/just-ended row
    input  wire        row_has_pixels,  // current y row has accepted >=1 pixel
    input  wire        boundary_event,  // combinational successful row-end event
    input  wire        scan_exhausted,  // capture.exhausted pulse after the last row
    input  wire        cancel,          // page abort / capture error pulse
    // Result / observability
    output wire        boundary_commit, // commit the staged bank at this boundary
    output reg  [1:0]  state,           // 0 idle, 1 pending, 2 switched, 3 expired
    output reg  [5:0]  declared_row,    // host-declared boundary row
    output reg  [5:0]  actual_row,      // row that actually used the new calibration
    output reg         late_flag,       // actual_row > declared_row (config was late)
    output reg         error_pulse,     // single-cycle illegal arm
    output reg         fired_pulse      // single-cycle switch executed at a boundary
);
    localparam [1:0] IDLE=2'd0, PENDING=2'd1, SWITCHED=2'd2, EXPIRED=2'd3;

    // Defensive normalization: an unconnected command input reads as z in
    // simulation and must behave as "no command".
    wire arm_req = (arm === 1'b1);

    // At a successful row-end event for row live_row, the row about to start is
    // live_row + 1.
    wire [6:0] next_row7 = {1'b0, live_row} + 1'b1;
    wire [5:0] next_row  = next_row7[5:0];
    wire       boundary_has_next = (next_row7 < page_height);

    // A declaration is legal only while a page is scanning and the named row
    // has not received any pixel yet.  When row_has_pixels is set the current
    // coordinate is already partial, so the target must be strictly later.
    wire arm_legal = page_running &&
                     ({1'b0, arm_row} < page_height) &&
                     (row_has_pixels ? (arm_row > live_row)
                                     : (arm_row >= live_row));

    // An arm landing on the same edge as a boundary is honoured for that
    // boundary using the freshly supplied row.
    wire arm_effective  = arm_req && arm_legal;
    wire [5:0] eff_declared = arm_effective ? arm_row : declared_row;
    wire       eff_pending  = arm_effective || (state == PENDING);
    wire       gen_available = (generation != 16'hffff);

    // Earliest boundary at/after the declaration where the staged table is
    // fully written.  This is combinational so calibration performs the bank
    // swap on the very same clock edge that ends the previous row.
    wire switch_now = boundary_event && boundary_has_next && eff_pending &&
                      cfg_open && cfg_complete && gen_available &&
                      (next_row >= eff_declared);

    assign boundary_commit = switch_now;

    always @(posedge clk) begin
        error_pulse <= (arm_req && !arm_legal) ? 1'b1 : 1'b0;
        fired_pulse <= switch_now ? 1'b1 : 1'b0;
        if (rst || page_start) begin
            state         <= IDLE;
            declared_row  <= 6'd0;
            actual_row    <= 6'd0;
            late_flag     <= 1'b0;
        end else if (switch_now) begin
            state        <= SWITCHED;
            declared_row <= eff_declared;
            actual_row   <= next_row;
            late_flag    <= (next_row != eff_declared);
        end else begin
            if (arm_effective) begin
                state        <= PENDING;
                declared_row <= arm_row;
                actual_row   <= 6'd0;
                late_flag    <= 1'b0;
            end else if (boundary_event && state == PENDING &&
                         next_row >= declared_row) begin
                // Declared boundary passed while the table was still incomplete
                // (or the version counter was full): keep waiting, mark late.
                late_flag <= 1'b1;
            end
            if ((scan_exhausted || cancel) && state == PENDING)
                state <= EXPIRED;
        end
    end
endmodule
