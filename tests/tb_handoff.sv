`timescale 1ns/1ps
// Dedicated verification for row-boundary exposure-calibration handoff.
//
// Two independently checked properties:
//   ATOMIC  - a row that already owns pixels keeps one frozen calibration bank
//             even if the live global calibration is swapped mid-row (unit
//             level: calibration + line_capture).
//   RANGE   - system level through reader_scanner:
//             * happy path: complete staged table, arm declared row 3; the
//               switch lands exactly on row 3 and every segment/line record
//               carries its row's generation; a band straddling the boundary
//               stays one continuous record with recoverable version coverage;
//             * host blocking with the old row stuck at the stream head keeps
//               the old generation stamp while the global version advanced;
//             * late path: declared row 2 reached while the table is incomplete
//               -> status shows pending + declared; completion later activates
//               at the actual row 3, observable in status and record stamps;
//             * expire path: a never-completed handoff never stalls the page
//               and status ends EXPIRED with actual row 0;
//             * a blocked one-row overlap page keeps its baseline stamps and
//               the final receipt carries the page baseline generation.
module tb_handoff;
    reg clk=0;
    always #5 clk=~clk;
    integer cycle=0;
    reg rst=1;

    // ---- DUT public interface (names match reader_scanner ports for .* ) ----
    reg cfg_begin=0, cfg_valid=0, cfg_commit=0, cfg_discard=0;
    reg [4:0] cfg_col=0;
    reg [7:0] cfg_dark=0, cfg_white=0;
    wire cfg_open, cfg_complete, cfg_error, cfg_committed;
    wire [15:0] generation;
    reg cfg_handoff=0;
    reg [5:0] handoff_row=0;
    wire [1:0] handoff_state;
    wire [5:0] handoff_declared, handoff_actual;
    wire handoff_error, handoff_fired;
    reg page_request=0, page_abort=0;
    wire page_ready, page_busy, page_rejected;
    reg [15:0] page_tag=0;
    reg [5:0] page_width=0, page_min_ink=1, page_join_gap=0;
    reg [6:0] page_height=0, page_band_gap=0;
    reg [7:0] page_threshold=100;
    reg sample_valid=0;
    wire sample_ready;
    reg [7:0] sample_gray=0;
    reg sample_end_line=0, sample_end_page=0;
    wire stream_valid, stream_first, stream_last;
    reg stream_ready=1;
    wire [31:0] stream_data;
    reg [4:0] status_addr=0;
    wire [31:0] status_data;

    integer ready_mode=0; // 0 always ready, 1 never, 2 periodic
    always @(negedge clk) begin
        if (ready_mode==0)
            stream_ready=1'b1;
        else if (ready_mode==1)
            stream_ready=1'b0;
        else
            stream_ready=(cycle%7==1 || cycle%7==2 || cycle%7==5);
    end

    reader_scanner dut(.*);

    // ---- packet collector + stalled-stream stability monitor ----
    integer npkt=0, widx=0, stalled=0;
    integer fired_count=0, error_count=0;
    reg [31:0] pkt [0:1023][0:5];
    reg previous_stalled=0;
    reg [31:0] previous_data;
    reg previous_first, previous_last;

    always @(posedge clk) begin
        if (!rst) begin
            cycle=cycle+1;
            if (handoff_fired) fired_count=fired_count+1;
            if (handoff_error) error_count=error_count+1;
            if (previous_stalled) begin
                if (!stream_valid || stream_data!==previous_data ||
                    stream_first!==previous_first || stream_last!==previous_last)
                    $fatal(1,"handoff TB: stream changed while stalled");
                stalled=stalled+1;
            end
            previous_stalled=stream_valid && !stream_ready;
            if (previous_stalled) begin
                previous_data=stream_data;
                previous_first=stream_first;
                previous_last=stream_last;
            end
            if (stream_valid && stream_ready) begin
                if (stream_first !== (widx==0) || stream_last !== (widx==5))
                    $fatal(1,"handoff TB: bad first/last word npkt=%0d word=%0d",npkt,widx);
                pkt[npkt][widx]=stream_data;
                if (widx==5) begin widx=0; npkt=npkt+1; end
                else widx=widx+1;
            end
        end else begin
            previous_stalled=0;
            widx=0;
        end
    end

    reg [31:0] sv;

    task tick;
        begin @(posedge clk); #1; end
    endtask

    task wait_npkt(input integer target, input integer timeout);
        integer t;
        begin
            t=0;
            while (npkt<target && t<timeout) begin tick(); t=t+1; end
            if (npkt!==target)
                $fatal(1,"handoff TB: timeout npkt=%0d target=%0d",npkt,target);
            repeat(4) tick();
        end
    endtask

    task wait_page_idle(input integer timeout);
        integer t;
        begin
            t=0;
            while (page_busy && t<timeout) begin tick(); t=t+1; end
            if (page_busy) $fatal(1,"handoff TB: page stayed busy");
        end
    endtask

    task read_status(input [4:0] addr);
        begin status_addr=addr; #1; sv=status_data; end
    endtask

    task check_hs(input [1:0] exp_state, input [5:0] exp_decl,
                  input [5:0] exp_act, input exp_late, input exp_complete);
        begin
            read_status(18);
            if (sv[13:12]!==exp_state || sv[5:0]!==exp_decl ||
                sv[11:6]!==exp_act || sv[15]!==exp_late || sv[14]!==exp_complete)
                $fatal(1,"status18 got %08h (state=%0d decl=%0d act=%0d late=%b comp=%b) wanted state=%0d decl=%0d act=%0d late=%b comp=%b",
                       sv, sv[13:12], sv[5:0], sv[11:6], sv[15], sv[14],
                       exp_state, exp_decl, exp_act, exp_late, exp_complete);
            if (handoff_state!==exp_state || handoff_declared!==exp_decl ||
                handoff_actual!==exp_act)
                $fatal(1,"handoff wires disagree with status18");
        end
    endtask

    // ---- DUT configuration / page / pixel tasks ----
    task cfg_begin_d;
        begin
            @(negedge clk); cfg_begin=1; tick();
            @(negedge clk); cfg_begin=0;
            if (!cfg_open) $fatal(1,"cfg_begin did not open");
        end
    endtask

    task cfg_entry_d(input [4:0] col, input [7:0] dark, white);
        begin
            @(negedge clk);
            cfg_valid=1; cfg_col=col; cfg_dark=dark; cfg_white=white;
            tick();
            @(negedge clk); cfg_valid=0;
            if (cfg_error) $fatal(1,"cfg entry col %0d refused",col);
        end
    endtask

    task cfg_table_d(input [7:0] dark, white);
        integer c;
        begin
            cfg_begin_d();
            for (c=0;c<32;c=c+1) cfg_entry_d(c[4:0],dark,white);
            if (!cfg_complete) $fatal(1,"table not complete after 32 entries");
        end
    endtask

    task arm_d(input [5:0] row);
        begin
            @(negedge clk); cfg_handoff=1; handoff_row=row;
            tick();
            @(negedge clk); cfg_handoff=0;
            #1;
            if (handoff_error) $fatal(1,"handoff arm rejected for row %0d",row);
        end
    endtask

    task page_d(input [15:0] id, input [5:0] w, input [6:0] h,
                input [7:0] thr, input [5:0] minimum, gap, input [6:0] vgap);
        integer att;
        begin
            @(negedge clk);
            page_tag=id; page_width=w; page_height=h; page_threshold=thr;
            page_min_ink=minimum; page_join_gap=gap; page_band_gap=vgap;
            page_request=1;
            att=0;
            while (!page_ready && att<10000) begin tick(); att=att+1; end
            if (att>=10000) $fatal(1,"page request never ready");
            tick();
            if (page_rejected) $fatal(1,"page %0h rejected",id);
            @(negedge clk); page_request=0;
            att=0;
            while (!sample_ready && att<10000) begin tick(); att=att+1; end
            if (att>=10000) $fatal(1,"capture never became ready");
        end
    endtask

    task pixel_d(input [7:0] gray, input le, pe);
        integer att;
        begin
            @(negedge clk);
            sample_valid=1; sample_gray=gray;
            sample_end_line=le; sample_end_page=pe;
            att=0;
            while (!sample_ready && att<20000) begin
                @(negedge clk); att=att+1;
            end
            if (att>=20000) $fatal(1,"sample input stalled");
            tick();
            @(negedge clk); sample_valid=0;
        end
    endtask

    task row_pattern(input [31:0] bits, input integer width, input integer last);
        integer x;
        begin
            for (x=0;x<width;x=x+1)
                pixel_d(bits[x] ? 8'd20 : 8'd230,
                        (x==width-1), last && (x==width-1));
        end
    endtask

    // Scan all packets of one page and verify per-record generation coverage.
    task automatic check_page(input [15:0] tag,
                              input [15:0] gen_before, gen_after,
                              input integer switch_row,
                              input integer want_cross,
                              output integer nseg, nline, nband, npage);
        integer p;
        reg [31:0] w0,w1,w2,w4;
        reg [15:0] g, gd;
        integer row;
        begin
            nseg=0; nline=0; nband=0; npage=0;
            gd = gen_after - gen_before;
            for (p=0;p<npkt;p=p+1) begin
                if (pkt[p][1][15:0] === tag) begin
                w0=pkt[p][0]; w1=pkt[p][1]; w2=pkt[p][2]; w4=pkt[p][4];
                case (w0[31:24])
                    8'h01: begin
                        nseg=nseg+1;
                        row=w2[13:8]; g=w1[31:16];
                        if (g !== ((row<switch_row)?gen_before:gen_after))
                            $fatal(1,"seg tag %0h row %0d gen %0d expected %0d",tag,row,g,
                                   (row<switch_row)?gen_before:gen_after);
                    end
                    8'h02: begin
                        nline=nline+1;
                        row=w2[29:24]; g=w1[31:16];
                        if (g !== ((row<switch_row)?gen_before:gen_after))
                            $fatal(1,"line tag %0h row %0d gen %0d expected %0d",tag,row,g,
                                   (row<switch_row)?gen_before:gen_after);
                    end
                    8'h03: begin
                        nband=nband+1;
                        g=w1[31:16];
                        if (want_cross) begin
                            if (w0[23:16]!==8'h01)
                                $fatal(1,"cross band %0h missing cross flag word0=%08h",tag,w0);
                            if (w4[7]!==1'b1 || w4[11:8]!==gd[3:0])
                                $fatal(1,"cross band %0h bad coverage word4=%08h",tag,w4);
                            if (g!==gen_before)
                                $fatal(1,"cross band %0h first gen %0d want %0d",tag,g,gen_before);
                        end else begin
                            if (w0[23:16]!==8'h00 || w4[7]!==1'b0 || w4[11:8]!==4'd0)
                                $fatal(1,"uniform band %0h encoded cross coverage w0=%08h w4=%08h",tag,w0,w4);
                            if (g!==gen_before)
                                $fatal(1,"uniform band %0h gen %0d want %0d",tag,g,gen_before);
                        end
                    end
                    8'h04: begin
                        npage=npage+1;
                        if (w1[31:16]!==gen_before)
                            $fatal(1,"receipt tag %0h baseline gen %0d want %0d",tag,w1[31:16],gen_before);
                    end
                    8'h05: $fatal(1,"unexpected failure receipt for tag %0h",tag);
                    default: $fatal(1,"unknown record kind %02h",w0[31:24]);
                endcase
                end
            end
        end
    endtask

    // =====================================================================
    // ATOMIC UNIT CHECK: calibration + line_capture only.  A live global bank
    // swap in the middle of a row must not change that row's classification;
    // the following row must use the new bank at the boundary.
    // =====================================================================
    reg arst=1;
    reg abegin=0, avalid=0, acommit=0, adiscard=0;
    reg [4:0] acol=0; reg [7:0] adark=0, awhite=0;
    wire aopen, aerr, acommitted, acomplete;
    wire [15:0] agen;
    wire [7:0] adark_o, awhite_o;
    reg astart=0;
    reg [5:0] awidth=6'd8;
    reg [6:0] aheight=7'd2;
    reg [7:0] athr=8'd100;
    reg apv=0; wire apr;
    reg [7:0] agray=0; reg ale=0, ape=0;
    wire [4:0] acol_c;
    wire arowbank, aactivebank;
    wire [5:0] alivey;
    wire apartial, abound;
    wire arv;
    reg arready=1'b1;
    wire [31:0] arbits;
    wire [5:0] arnum;
    wire [5:0] arlo, arhi;
    wire arlast;
    wire [15:0] argen;
    wire aerrv; wire [3:0] aecode; wire [4:0] aecol; wire [5:0] aerow;
    wire aactive, aexh;

    calibration atom_cal(
        .clk(clk), .rst(arst), .page_busy(1'b0),
        .begin_cfg(abegin), .cfg_valid(avalid), .cfg_col(acol),
        .cfg_dark(adark), .cfg_white(awhite), .commit_cfg(acommit),
        .discard_cfg(adiscard), .cfg_open(aopen), .cfg_error(aerr),
        .cfg_committed(acommitted), .cfg_complete(acomplete),
        .generation(agen), .sample_col(acol_c),
        .sample_row_bank(arowbank), .active_bank(aactivebank),
        .boundary_commit(1'b0), .dark(adark_o), .white(awhite_o)
    );
    line_capture atom_cap(
        .clk(clk), .rst(arst), .start(astart), .cancel(1'b0),
        .width(awidth), .height(aheight), .threshold(athr),
        .pixel_valid(apv), .pixel_ready(apr), .pixel(agray),
        .pixel_line_end(ale), .pixel_page_end(ape),
        .cal_col(acol_c), .cal_dark(adark_o), .cal_white(awhite_o),
        .cal_active_bank(aactivebank), .cal_generation(agen),
        .row_bank(arowbank), .live_row(alivey), .row_has_pixels(apartial),
        .boundary_event(abound), .row_generation(argen),
        .row_valid(arv), .row_ready(arready), .row_bits(arbits),
        .row_number(arnum), .row_low_clip(arlo), .row_high_clip(arhi),
        .row_last(arlast), .error_valid(aerrv), .error_code(aecode),
        .error_col(aecol), .error_row(aerow), .active(aactive),
        .exhausted(aexh)
    );

    task atom_table(input [7:0] dark, white);
        integer c;
        begin
            @(negedge clk); abegin=1; tick();
            @(negedge clk); abegin=0;
            if (!aopen) $fatal(1,"atom cfg begin failed");
            for (c=0;c<32;c=c+1) begin
                @(negedge clk);
                avalid=1; acol=c[4:0]; adark=dark; awhite=white;
                tick();
                @(negedge clk); avalid=0;
                if (aerr) $fatal(1,"atom entry error");
            end
            @(negedge clk); acommit=1; tick();
            if (!acommitted || aerr) $fatal(1,"atom commit failed");
            @(negedge clk); acommit=0;
        end
    endtask

    task atom_pixel(input [7:0] gray, input le, pe);
        integer att;
        begin
            @(negedge clk);
            apv=1; agray=gray; ale=le; ape=pe;
            att=0;
            while (!apr && att<1000) begin @(negedge clk); att=att+1; end
            if (att>=1000) $fatal(1,"atom pixel ready timeout");
            tick();
            @(negedge clk); apv=0;
        end
    endtask

    task atom_check_row(input [31:0] exp_bits, input [15:0] exp_gen,
                        input [5:0] exp_lo, exp_hi, input [5:0] exp_num,
                        input exp_last);
        begin
            #1;
            if (arv!==1'b1) $fatal(1,"atom: row_valid missing");
            if (arbits!==exp_bits)
                $fatal(1,"ATOMIC row%0d bits=%08h expected %08h (mid-row swap leaked)",
                       exp_num,arbits,exp_bits);
            if (argen!==exp_gen)
                $fatal(1,"ATOMIC row%0d gen=%0d expected %0d",exp_num,argen,exp_gen);
            if (arlo!==exp_lo || arhi!==exp_hi)
                $fatal(1,"ATOMIC row%0d clips lo=%0d hi=%0d expected %0d/%0d",
                       exp_num,arlo,arhi,exp_lo,exp_hi);
            if (arnum!==exp_num || arlast!==exp_last)
                $fatal(1,"ATOMIC row number/last mismatch");
            @(posedge clk); #1;
            if (arv!==1'b0) $fatal(1,"atom row_valid did not clear");
        end
    endtask

    task run_atomic_unit;
        begin
            arst=1; repeat(3) tick(); arst=0; repeat(2) tick();
            // Table A then B; after the second commit the live bank is bank0=B.
            atom_table(8'd10, 8'd240);   // gen1 -> bank1 = A
            atom_table(8'd30, 8'd200);   // gen2 -> bank0 = B (30/200)
            @(negedge clk); astart=1; tick();
            @(negedge clk); astart=0;
            // Row 0 freezes bank0 = B (gen2).  Send the first three pixels,
            // then swap the LIVE calibration to table C mid-row.
            atom_pixel(8'd20,0,0);
            atom_pixel(8'd60,0,0);
            atom_pixel(8'd100,0,0);
            atom_table(8'd120, 8'd180); // gen3 -> bank1 = C, live bank swaps now
            if (aactivebank!==1'b1 || arowbank!==1'b0 || agen!==16'd3)
                $fatal(1,"ATOMIC setup: live bank=%0d frozen row bank=%0d gen=%0d",
                       aactivebank,arowbank,agen);
            // Remaining pixels of row 0 must still classify under B:
            // B(30,200,T100) sequence -> ink cols 0,1 only => bits 0x03,
            // low clip 1 (gray20), high clip 2 (gray210,240).
            atom_pixel(8'd150,0,0);
            atom_pixel(8'd180,0,0);
            atom_pixel(8'd190,0,0);
            atom_pixel(8'd210,0,0);
            atom_pixel(8'd240,1'b1,1'b0);
            atom_check_row(32'h00000003, 16'd2, 7'd1, 7'd2, 6'd0, 1'b0);
            // The handshake loaded bank1=C / gen3 for row 1.  Same grays now
            // classify under C(120,180): ink cols 0,1,2 => bits 0x07,
            // low clip 3 (20,60,100), high clip 3 (190,210,240).
            atom_pixel(8'd20,1'b0,1'b0);
            atom_pixel(8'd60,1'b0,1'b0);
            atom_pixel(8'd100,1'b0,1'b0);
            atom_pixel(8'd150,1'b0,1'b0);
            atom_pixel(8'd180,1'b0,1'b0);
            atom_pixel(8'd190,1'b0,1'b0);
            atom_pixel(8'd210,1'b0,1'b0);
            atom_pixel(8'd240,1'b1,1'b1);
            atom_check_row(32'h00000007, 16'd3, 7'd3, 7'd3, 6'd1, 1'b1);
            $display("PASS ATOMIC row-internal bank freeze across mid-row swap");
        end
    endtask

    // =====================================================================
    // Main system sequence
    // =====================================================================
    integer nseg,nline,nband,npage;
    integer base_pkt;
    integer fired_before;
    initial begin : main_seq
        if ($test$plusargs("vcd")) begin
            $dumpfile("build/handoff.vcd");
            $dumpvars(0,tb_handoff);
        end
        repeat(2) @(negedge clk);
        run_atomic_unit();

        // Release the system DUT reset.
        rst=1; repeat(3) tick(); rst=0; repeat(2) tick();

        // -----------------------------------------------------------------
        // Phase A: complete staged table + arm at row 3; cross-version band;
        // deterministic host block with the old row stuck at stream head.
        // -----------------------------------------------------------------
        ready_mode=0;
        cfg_table_d(8'd60,8'd200);                 // T1 complete in inactive bank
        page_d(16'h00A1,6'd8,7'd6,8'd100,6'd1,6'd0,7'd2);
        arm_d(6'd3);
        check_hs(2'd1,6'd3,6'd0,1'b0,1'b1);        // pending, declared 3, complete
        if (fired_count!==0 || error_count!==0)
            $fatal(1,"Phase A: unexpected pulses after arm");

        row_pattern(32'h0000000F,8,0);             // row 0 (gen 0 / default cal)
        row_pattern(32'h0000000F,8,0);             // row 1
        wait_npkt(4, 20000);                        // seg+line per row drained
        repeat(3) tick();
        if (dut.output_stream.active!==1'b0)
            $fatal(1,"Phase A: stream not idle before block injection");

        ready_mode=1;
        @(negedge clk);
        row_pattern(32'h0000000F,8,0);             // row 2 ends at boundary -> fire
        if (handoff_fired!==1'b1)
            $fatal(1,"Phase A: handoff did not fire exactly at declared row 3 boundary");
        check_hs(2'd2,6'd3,6'd3,1'b0,1'b0);         // switched at actual 3; session closed
        if (generation!==16'd1) $fatal(1,"Phase A: generation=%0d want 1",generation);

        repeat(120) tick();                          // host keeps blocking
        if (stalled<10) $fatal(1,"Phase A: expected real stream stalls, got %0d",stalled);
        // The stuck head record is row 2's segment, produced under gen 0 and
        // must still expose the old basis although global generation is now 1.
        if (dut.output_stream.holding[31:0]!==32'h01000000)
            $fatal(1,"Phase A: blocked head word0=%08h",dut.output_stream.holding[31:0]);
        if (dut.output_stream.holding[63:32]!==32'h000000A1)
            $fatal(1,"Phase A: blocked old record stamp=%08h",dut.output_stream.holding[63:32]);
        check_hs(2'd2,6'd3,6'd3,1'b0,1'b0);         // observable while host blocked

        ready_mode=0;
        @(negedge clk);
        row_pattern(32'h0000000F,8,0);             // row 3 (gen 1 / T1 clips)
        row_pattern(32'h0000000F,8,0);             // row 4
        row_pattern(32'h0000000F,8,1);             // row 5 (page last)
        wait_npkt(14, 30000);
        wait_page_idle(20000);

        check_page(16'h00A1,16'd0,16'd1,3,1, nseg,nline,nband,npage);
        if (nseg!==6 || nline!==6 || nband!==1 || npage!==1)
            $fatal(1,"Phase A counts seg=%0d line=%0d band=%0d page=%0d",nseg,nline,nband,npage);

        // Exact content: old rows have no clips under default (0/255); new
        // rows under T1 (60/200) clip all four dark-side and four white-side
        // pixels while keeping the same ink bits.
        begin : a_exact
            integer p; reg [31:0] w2,w3;
            for (p=0;p<npkt;p=p+1) begin
                if (pkt[p][1][15:0]===16'h00A1) begin
                if (pkt[p][0][31:24]===8'h02) begin
                    w2=pkt[p][2]; w3=pkt[p][3];
                    if (w2[21:16]!==6'd4 || w2[13:8]!==6'd1)
                        $fatal(1,"A line ink/seg bad: %08h",w2);
                    if (w2[29:24]<6'd3) begin
                        if (w3[21:16]!==7'd0 || w3[5:0]!==7'd0)
                            $fatal(1,"A old row clips changed: w3=%08h row=%0d",w3,w2[29:24]);
                    end else begin
                        if (w3[21:16]!==7'd4 || w3[5:0]!==7'd4)
                            $fatal(1,"A new row clips wrong: w3=%08h row=%0d",w3,w2[29:24]);
                    end
                end
                if (pkt[p][0][31:24]===8'h01) begin
                    w2=pkt[p][2];
                    if (w2[28:24]!==5'd0 || w2[20:16]!==5'd3 || w2[5:0]!==6'd4)
                        $fatal(1,"A segment geometry/ink bad: %08h",w2);
                end
                if (pkt[p][0][31:24]===8'h03) begin
                    if (pkt[p][0]!==32'h03010000 ||
                        pkt[p][1]!==32'h000000A1 ||
                        pkt[p][2]!==32'h00030005 ||
                        pkt[p][3]!==32'h00180006 ||
                        pkt[p][4]!==32'h00000186 ||
                        pkt[p][5]!==32'h00000000)
                        $fatal(1,"A cross-band record mismatch: %08h %08h %08h %08h %08h %08h",
                               pkt[p][0],pkt[p][1],pkt[p][2],pkt[p][3],pkt[p][4],pkt[p][5]);
                end
                if (pkt[p][0][31:24]===8'h04) begin
                    if (pkt[p][0]!==32'h04080003 || pkt[p][1]!==32'h000000A1 ||
                        pkt[p][2]!==32'h00300018 || pkt[p][3]!==32'h000C000C ||
                        pkt[p][4]!==32'h06060005 || pkt[p][5]!==32'h00060001)
                        $fatal(1,"A receipt mismatch: %08h %08h %08h %08h %08h %08h",
                               pkt[p][0],pkt[p][1],pkt[p][2],pkt[p][3],pkt[p][4],pkt[p][5]);
                end
                end
            end
        end
        $display("PASS RANGE-A declared=3 actual=3 per-row stamps + cross-band coverage + blocked old record");

        // -----------------------------------------------------------------
        // Phase A2: blocked one-row overlap page while host never ready;
        // old (current-generation) records and the receipt stay consistent.
        // -----------------------------------------------------------------
        ready_mode=1;
        base_pkt=npkt;
        page_d(16'h00A2,6'd1,7'd1,8'd127,6'd1,6'd0,7'd0);
        pixel_d(8'd10,1'b1,1'b1);
        repeat(60) tick();
        if (npkt!==base_pkt) $fatal(1,"A2: blocked host consumed %0d packets",npkt-base_pkt);
        if (page_busy || !stream_valid)
            $fatal(1,"A2: receipt did not enqueue behind backpressure page_busy=%b valid=%b",page_busy,stream_valid);
        if (dut.output_stream.holding[63:32]!==32'h000100A2)
            $fatal(1,"A2: stuck record stamp=%08h",dut.output_stream.holding[63:32]);
        read_status(12);
        if (sv!==32'h00A20001) $fatal(1,"A2 status12=%08h want 00A20001",sv);
        ready_mode=0;
        wait_npkt(base_pkt+4, 20000);
        wait_page_idle(10000);
        check_page(16'h00A2,16'd1,16'd1,0,0, nseg,nline,nband,npage);
        if (nseg!==1 || nline!==1 || nband!==1 || npage!==1)
            $fatal(1,"A2 counts seg=%0d line=%0d band=%0d page=%0d",nseg,nline,nband,npage);
        $display("PASS RANGE-A2 host-blocked overlap page records keep gen=1 and baseline receipt");

        // -----------------------------------------------------------------
        // Phase B: declared row 2 while table incomplete; late activation at
        // the earliest complete boundary (row 3); status exposes both rows.
        // -----------------------------------------------------------------
        cfg_begin_d();
        begin : b_partial
            integer c;
            for (c=0;c<10;c=c+1) cfg_entry_d(c[4:0],8'd60,8'd200);
        end
        page_d(16'h00B1,6'd8,7'd6,8'd100,6'd1,6'd0,7'd2);
        arm_d(6'd2);
        check_hs(2'd1,6'd2,6'd0,1'b0,1'b0); // incomplete at arm time? entries 0..9 only
        // The check above reads complete=0; correct expectation:
        if (sv[14]!==1'b0) $fatal(1,"B: staged table unexpectedly complete");
        ready_mode=2;
        base_pkt=npkt;
        row_pattern(32'h0000000F,8,0);             // row 0 -> gen 1
        row_pattern(32'h0000000F,8,0);             // row 1 end = declared boundary 2
        check_hs(2'd1,6'd2,6'd0,1'b1,1'b0);        // missed: late sticky, still pending
        begin : b_finish
            integer c;
            for (c=10;c<32;c=c+1) cfg_entry_d(c[4:0],8'd60,8'd200);
        end
        if (!cfg_complete) $fatal(1,"B: table did not become complete");
        row_pattern(32'h0000000F,8,0);             // row 2 still gen 1; end -> late fire at 3
        if (handoff_fired!==1'b1) $fatal(1,"B: late handoff did not fire");
        check_hs(2'd2,6'd2,6'd3,1'b1,1'b0);
        if (generation!==16'd2) $fatal(1,"B: generation=%0d want 2",generation);
        row_pattern(32'h0000000F,8,0);             // row 3 -> gen 2
        row_pattern(32'h0000000F,8,0);             // row 4
        row_pattern(32'h0000000F,8,1);             // row 5
        wait_npkt(base_pkt+14, 30000);
        wait_page_idle(20000);
        check_page(16'h00B1,16'd1,16'd2,3,1, nseg,nline,nband,npage);
        if (nseg!==6 || nline!==6 || nband!==1 || npage!==1)
            $fatal(1,"B counts seg=%0d line=%0d band=%0d page=%0d",nseg,nline,nband,npage);
        begin : b_band
            integer p;
            for (p=0;p<npkt;p=p+1)
                if (pkt[p][0][31:24]===8'h03 && pkt[p][1][15:0]===16'h00B1) begin
                    if (pkt[p][0]!==32'h03010000 || pkt[p][1]!==32'h000100B1 ||
                        pkt[p][4]!==32'h00000186)
                        $fatal(1,"B late cross-band encoding=%08h %08h %08h",
                               pkt[p][0],pkt[p][1],pkt[p][4]);
                end
        end
        $display("PASS RANGE-B incomplete-at-boundary -> actual row 3 observable; cross range gen[1..2]");

        // -----------------------------------------------------------------
        // Phase C: handoff never completes; scan must not stall and the
        // descriptor expires at page end with actual row 0; all stamps stay
        // on the page baseline generation.
        // -----------------------------------------------------------------
        cfg_begin_d();
        begin : c_partial
            integer c;
            for (c=0;c<6;c=c+1) cfg_entry_d(c[4:0],8'd100,8'd200);
        end
        base_pkt=npkt;
        fired_before=fired_count;
        page_d(16'h00C1,6'd8,7'd4,8'd100,6'd1,6'd0,7'd0);
        arm_d(6'd1);
        check_hs(2'd1,6'd1,6'd0,1'b0,1'b0);
        ready_mode=0;
        row_pattern(32'hFFFFFFFF,8,0);
        row_pattern(32'hFFFFFFFF,8,0);
        row_pattern(32'hFFFFFFFF,8,0);
        row_pattern(32'hFFFFFFFF,8,1);
        wait_npkt(base_pkt+10, 30000);
        wait_page_idle(20000);
        repeat(6) tick();
        check_hs(2'd3,6'd1,6'd0,1'b1,1'b0);         // EXPIRED, never activated
        if (fired_count!==fired_before)
            $fatal(1,"C: an incomplete handoff must not fire");
        check_page(16'h00C1,16'd2,16'd2,0,0, nseg,nline,nband,npage);
        if (nseg!==4 || nline!==4 || nband!==1 || npage!==1)
            $fatal(1,"C counts seg=%0d line=%0d band=%0d page=%0d",nseg,nline,nband,npage);
        if (error_count!==0) $fatal(1,"unexpected handoff/cfg errors: %0d",error_count);
        $display("PASS RANGE-C incomplete-never-complete -> EXPIRED at page end, scan ran, all stamps baseline gen=2");

        // -----------------------------------------------------------------
        // Phase D: illegal handoff declarations and conflicting cfg commands
        // raise single-cycle error pulses without disturbing settled state.
        // Phase C left its partial staging session open.
        // -----------------------------------------------------------------
        ready_mode=0;
        repeat(4) tick();
        if (page_busy) $fatal(1,"D: expected idle page session");
        @(negedge clk); cfg_handoff=1; handoff_row=6'd0; tick();
        if (handoff_error!==1'b1) $fatal(1,"D: arm while no page running must pulse handoff_error");
        @(negedge clk); cfg_handoff=0;
        repeat(2) tick();
        if (error_count!==1) $fatal(1,"D: handoff error count=%0d want 1",error_count);
        read_status(18);
        if (sv[13:12]!==2'd3 || sv[5:0]!==6'd1)
            $fatal(1,"D: illegal idle arm disturbed expired descriptor: %08h",sv);
        @(negedge clk); cfg_begin=1; tick();
        if (cfg_error!==1'b1) $fatal(1,"D: cfg_begin while session open must cfg_error");
        @(negedge clk); cfg_begin=0;
        @(negedge clk); cfg_discard=1; tick();
        if (cfg_error!==1'b0 || cfg_open!==1'b0)
            $fatal(1,"D: discard of open partial session failed err=%b open=%b",cfg_error,cfg_open);
        @(negedge clk); cfg_discard=0;
        repeat(2) tick();
        $display("PASS RANGE-D illegal arm/conflict reported, state intact, staging discardable");

        // -----------------------------------------------------------------
        // Phase E: two sequential handoffs on one page; a single band then
        // covers three generations (span=2) and re-arms from SWITCHED.
        // Generation lineage: 2 (rows0-1) -> 3 (rows2-4) -> 4 (rows5-7).
        // -----------------------------------------------------------------
        ready_mode=0;
        cfg_table_d(8'd20,8'd220);                 // T2 into inactive bank (bank1)
        base_pkt=npkt;
        page_d(16'h00E1,6'd8,7'd8,8'd100,6'd1,6'd0,7'd2);
        arm_d(6'd2);                               // first boundary: row 2
        row_pattern(32'h0000000F,8,0);             // row 0, gen 2
        row_pattern(32'h0000000F,8,0);             // row 1 end -> first fire
        check_hs(2'd2,6'd2,6'd2,1'b0,1'b0);
        if (generation!==16'd3) $fatal(1,"E: gen after first handoff=%0d",generation);
        cfg_table_d(8'd100,8'd180);                // T3 into the other bank (bank0)
        arm_d(6'd5);                               // second boundary: row 5
        check_hs(2'd1,6'd5,6'd0,1'b0,1'b1);
        row_pattern(32'h0000000F,8,0);             // row 2, gen 3
        row_pattern(32'h0000000F,8,0);             // row 3, gen 3
        row_pattern(32'h0000000F,8,0);             // row 4 end -> second fire
        if (handoff_fired!==1'b1) $fatal(1,"E: second handoff did not fire");
        check_hs(2'd2,6'd5,6'd5,1'b0,1'b0);
        if (generation!==16'd4) $fatal(1,"E: gen after second handoff=%0d",generation);
        row_pattern(32'h0000000F,8,0);             // row 5, gen 4
        row_pattern(32'h0000000F,8,0);             // row 6, gen 4
        row_pattern(32'h0000000F,8,1);             // row 7 last, gen 4
        wait_npkt(base_pkt+18, 30000);
        wait_page_idle(20000);
        begin : e_check
            integer p, eline, eseg, eband, epage, erow;
            reg [31:0] w0,w1,w2,w4;
            reg [15:0] eg;
            eline=0; eseg=0; eband=0; epage=0;
            for (p=0;p<npkt;p=p+1) begin
                if (pkt[p][1][15:0]===16'h00E1) begin
                    w0=pkt[p][0]; w1=pkt[p][1]; w2=pkt[p][2]; w4=pkt[p][4];
                    if (w0[31:24]===8'h02) begin
                        eline=eline+1; erow=w2[29:24]; eg=w1[31:16];
                        if (eg !== (erow<2 ? 16'd2 : (erow<5 ? 16'd3 : 16'd4)))
                            $fatal(1,"E line row%0d gen%0d wrong",erow,eg);
                    end else if (w0[31:24]===8'h01) begin
                        eseg=eseg+1; erow=w2[13:8]; eg=w1[31:16];
                        if (eg !== (erow<2 ? 16'd2 : (erow<5 ? 16'd3 : 16'd4)))
                            $fatal(1,"E seg row%0d gen%0d wrong",erow,eg);
                    end else if (w0[31:24]===8'h03) begin
                        eband=eband+1;
                        if (w0!==32'h03010000 || w1!==32'h000200E1 ||
                            w2!==32'h00030007 || w4!==32'h00000288)
                            $fatal(1,"E three-version band mismatch: %08h %08h %08h %08h",
                                   w0,w1,w2,w4);
                    end else if (w0[31:24]===8'h04) begin
                        epage=epage+1;
                        if (w1[31:16]!==16'd2) $fatal(1,"E receipt baseline gen=%0d",w1[31:16]);
                    end else $fatal(1,"E unexpected record kind %02h",w0[31:24]);
                end
            end
            if (eline!==8 || eseg!==8 || eband!==1 || epage!==1)
                $fatal(1,"E counts line=%0d seg=%0d band=%0d page=%0d",eline,eseg,eband,epage);
            if (error_count!==1) $fatal(1,"E: unexpected errors count=%0d",error_count);
        end
        $display("PASS RANGE-E two handoffs/page: 3-generation band span=2, re-arm works");

        $display("PASS HANDOFF all checks: atomic-row + cross-version ranges + late/expire + blocking consistency");
        $display("  packets=%0d stalled_cycles=%0d handoff_fires=%0d errors=%0d",
                 npkt,stalled,fired_count,error_count);
        $finish;
    end

    initial begin
        #30000000;
        $fatal(1,"tb_handoff global timeout");
    end
endmodule
