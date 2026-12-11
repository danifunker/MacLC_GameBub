// ============================================================================
// gb_cue.sv — the CD-ROM's track table, built from a .cue sheet read one byte
// at a time (or set to one data track for an image without a cue).
//
// The rules are MiSTer Main's (support/mac/mac_cdrom.cpp mount_cue), for a
// cue that names ONE file (the usual single-.bin rip; a second FILE line
// makes the cue unusable):
//   TRACK nn <type>    AUDIO, MODE1/2352, MODE1/2048, MODE2/2352, MODE2/2336
//   PREGAP mm:ss:ff    frames not in the file: they shift everything after
//   INDEX 00 mm:ss:ff  start of the track's pregap in the file
//   INDEX 01 mm:ss:ff  start of the track (file frame) -> a table entry
// Disc LBAs are 0-based (no +150). For a track, file frame = disc LBA -
// synth, where synth is the sum of PREGAP lines so far. A track ends where the
// next one's INDEX 00 (or INDEX 01) is; the last one ends with the file,
// whose frame count the caller gives with fin_v once it knows the file size.
// Other lines (REM, TITLE, PERFORMER, FLAGS, CATALOG, ...) are ignored, as are
// bytes >= 0x80 (a UTF-8 byte-order mark, for one).
//
// The table (up to 99 tracks) lives in LUT RAM with one asynchronous read
// port, rd_k, for the TOC blob and the audio-frame lookup.
// ============================================================================
`default_nettype none

module gb_cue (
	input  wire        clk,
	input  wire        clr,           // start over: no tracks

	// the cue text, one byte per cycle, then in_eof after the last byte
	input  wire        in_v,
	input  wire  [7:0] in_b,
	input  wire        in_eof,

	// or: one data track from frame 0 (an image without a cue)
	input  wire        raw_v,
	input  wire  [2:0] raw_mode,

	// close the last track: the image file holds fin_frames frames
	input  wire        fin_v,
	input  wire [23:0] fin_frames,

	output reg         ok,            // the table is usable (2 cycles after in_eof; after raw_v)
	output reg   [6:0] ntracks,
	output reg   [6:0] dtrk,          // first data track, 1-based; 0 = none
	output reg   [2:0] last_mode,     // the last track's mode (its sector size)
	output reg   [2:0] dt_mode,       // the data track: mode,
	output reg  [23:0] dt_start,      //   first disc LBA,
	output reg  [23:0] dt_end,        //   one past its last,
	output reg  [23:0] dt_ff1,        //   file frame of its first sector
	output reg  [23:0] leadout,

	input  wire  [6:0] rd_k,
	output wire  [2:0] rd_mode,
	output wire [23:0] rd_start,
	output wire [23:0] rd_end,
	output wire [23:0] rd_synth,
	output wire [15:0] rd_pregap
);

	// Track modes (also used by gb_blockdev)
	localparam [2:0] M_AUDIO = 3'd0, M1_2352 = 3'd1, M1_2048 = 3'd2,
	                 M2_2352 = 3'd3, M2_2336 = 3'd4;
	localparam [6:0] MAX_TRACKS = 7'd99;

	// ---- the table: {mode, start, synth, pregap} and end, in LUT RAM ----
	(* ram_style = "distributed" *) reg [66:0] tab_m [0:127];
	(* ram_style = "distributed" *) reg [23:0] tab_e [0:127];
	reg        m_we, e_we;
	reg  [6:0] m_wa, e_wa;
	reg [66:0] m_wd;
	reg [23:0] e_wd;
	always @(posedge clk) if (m_we) tab_m[m_wa] <= m_wd;
	always @(posedge clk) if (e_we) tab_e[e_wa] <= e_wd;
	wire [66:0] rd_m = tab_m[rd_k];
	assign rd_mode   = rd_m[66:64];
	assign rd_start  = rd_m[63:40];
	assign rd_synth  = rd_m[39:16];
	assign rd_pregap = rd_m[15:0];
	assign rd_end    = tab_e[rd_k];

	// ---- the line being read ----
	reg        tok_in;                // inside a token
	reg        line_tok;              // the line has had a token
	reg  [1:0] fld;                   // which token (0 = keyword), saturating at 3
	reg [31:0] kw;                    // the keyword's first four characters
	reg  [3:0] tpos;                  // position in the token, saturating
	reg  [7:0] c0, c4, c7, c8;        // characters of the token (for the TRACK type)
	reg  [1:0] part;                  // mm:ss:ff field
	reg  [7:0] v0, v1, v2;            // its numbers
	reg  [7:0] num1;                  // the second token's number (INDEX nn)

	// ---- parse state ----
	reg        have_file, have_trk, full, err, i0_v, eof_p;
	reg  [2:0] cur_mode;
	reg [23:0] i0, pending, synth;
	reg [23:0] p_idx1, p_synth, p_start;  // the previous track

	wire       b_ws    = in_b == 8'h20 || in_b == 8'h09;
	wire       b_eol   = in_b == 8'h0A || in_b == 8'h0D;
	wire       b_skip  = in_b[7] || in_b == 8'h00;
	wire [7:0] b_uc    = (in_b >= 8'h61 && in_b <= 8'h7A) ? in_b - 8'h20 : in_b;
	wire       b_dig   = in_b >= 8'h30 && in_b <= 8'h39;
	wire [3:0] b_val   = in_b[3:0];

	// mm:ss:ff of the line's last token, in frames
	wire [13:0] msf_ms = {v0, 6'd0} - {4'd0, v0, 2'd0} + {6'd0, v1};       // m*60 + s
	wire [23:0] msf    = {4'd0, msf_ms, 6'd0} + {7'd0, msf_ms, 3'd0}
	                   + {9'd0, msf_ms, 1'b0} + {10'd0, msf_ms} + {16'd0, v2};   // *75 + f

	// The TRACK type, from the token's characters
	reg  [2:0] t_mode;
	reg        t_ok;
	always @(*) begin
		t_ok   = 1'b1;
		t_mode = M1_2352;
		if (c0 == "A")                                      t_mode = M_AUDIO;
		else if (c0 != "M")                                 t_ok   = 1'b0;
		else if (c4 == "1" && c7 == "0")                    t_mode = M1_2048;
		else if (c4 == "1" && c7 == "3" && c8 == "5")       t_mode = M1_2352;
		else if (c4 == "2" && c7 == "3" && c8 == "5")       t_mode = M2_2352;
		else if (c4 == "2" && c7 == "3" && c8 == "3")       t_mode = M2_2336;
		else                                                t_ok   = 1'b0;
	end

	// A new track from INDEX 01 at file frame `msf`
	wire [23:0] n_synth  = synth + pending;
	wire [23:0] n_start  = n_synth + msf;
	wire [23:0] n_pg     = (i0_v ? msf - i0 : 24'd0) + pending;
	wire [23:0] n_bound  = i0_v ? i0 : msf;
	wire [23:0] prev_end = (n_bound > p_idx1) ? p_synth + n_bound : p_start;
	wire [23:0] last_end = (fin_frames > p_idx1) ? p_synth + fin_frames : p_start;

	localparam [31:0] KW_FILE = "FILE", KW_TRACK = "TRAC", KW_INDEX = "INDE", KW_PREGAP = "PREG";

	wire line_end = in_eof || (in_v && b_eol);

	always @(posedge clk) begin
		m_we  <= 1'b0;
		e_we  <= 1'b0;
		eof_p <= 1'b0;
		// the cycle after in_eof, once the last line has been acted on
		if (eof_p) ok <= !err && ntracks != 7'd0;
		if (clr) begin
			ok <= 1'b0; ntracks <= 7'd0; dtrk <= 7'd0; last_mode <= M1_2048;
			dt_mode <= M1_2048; dt_start <= 24'd0; dt_end <= 24'd0; dt_ff1 <= 24'd0;
			leadout <= 24'd0;
			have_file <= 1'b0; have_trk <= 1'b0; full <= 1'b0; err <= 1'b0; i0_v <= 1'b0;
			cur_mode <= M1_2352; i0 <= 24'd0; pending <= 24'd0; synth <= 24'd0;
			p_idx1 <= 24'd0; p_synth <= 24'd0; p_start <= 24'd0;
			tok_in <= 1'b0; line_tok <= 1'b0; fld <= 2'd0; kw <= 32'd0;
		end else if (raw_v) begin
			m_we <= 1'b1; m_wa <= 7'd0; m_wd <= {raw_mode, 24'd0, 24'd0, 16'd0};
			ok <= 1'b1; ntracks <= 7'd1; dtrk <= 7'd1; last_mode <= raw_mode;
			dt_mode <= raw_mode; dt_start <= 24'd0; dt_ff1 <= 24'd0;
			p_idx1 <= 24'd0; p_synth <= 24'd0; p_start <= 24'd0;
		end else if (fin_v) begin
			if (ntracks != 7'd0) begin
				e_we <= 1'b1; e_wa <= ntracks - 7'd1; e_wd <= last_end;
				leadout <= last_end;
				if (dtrk == ntracks) dt_end <= last_end;
			end
		end else if (line_end) begin
			// ---- act on the line ----
			if (!full && line_tok) begin
				if (kw == KW_FILE && fld >= 2'd2) begin
					if (have_file || c0 != "B") err <= 1'b1;   // one BINARY file only
					have_file <= 1'b1;
				end else if (kw == KW_TRACK && fld >= 2'd2) begin
					if (ntracks == MAX_TRACKS) full <= 1'b1;
					else begin
						if (!t_ok) err <= 1'b1;
						cur_mode <= t_mode;
						have_trk <= 1'b1;
						i0_v     <= 1'b0;
					end
				end else if (kw == KW_PREGAP && fld >= 2'd1) begin
					pending <= pending + msf;
				end else if (kw == KW_INDEX && fld >= 2'd2 && have_trk) begin
					if (!have_file) err <= 1'b1;
					if (num1 == 8'd0) begin
						i0   <= msf;
						i0_v <= 1'b1;
					end else if (num1 == 8'd1) begin
						m_we <= 1'b1; m_wa <= ntracks;
						m_wd <= {cur_mode, n_start, n_synth, (n_pg[23:16] != 8'd0) ? 16'hFFFF : n_pg[15:0]};
						if (ntracks != 7'd0) begin
							e_we <= 1'b1; e_wa <= ntracks - 7'd1; e_wd <= prev_end;
							if (dtrk == ntracks) dt_end <= prev_end;
						end
						if (cur_mode != M_AUDIO && dtrk == 7'd0) begin
							dtrk     <= ntracks + 7'd1;
							dt_mode  <= cur_mode;
							dt_start <= n_start;
							dt_ff1   <= msf;
						end
						p_idx1    <= msf;
						p_synth   <= n_synth;
						p_start   <= n_start;
						synth     <= n_synth;
						pending   <= 24'd0;
						last_mode <= cur_mode;
						ntracks   <= ntracks + 7'd1;
					end
				end
			end
			tok_in   <= 1'b0;
			line_tok <= 1'b0;
			fld      <= 2'd0;
			kw       <= 32'd0;
			eof_p    <= in_eof;
		end else if (in_v && !b_skip) begin
			if (b_ws) begin
				tok_in <= 1'b0;
			end else if (!tok_in) begin
				// a token starts
				tok_in   <= 1'b1;
				line_tok <= 1'b1;
				if (line_tok && fld != 2'd3) fld <= fld + 2'd1;
				if (line_tok && fld == 2'd1) num1 <= v0;   // the second token has ended
				if (!line_tok) kw <= {24'd0, b_uc};
				tpos <= 4'd1;
				c0   <= b_uc;
				c4   <= 8'd0;
				c7   <= 8'd0;
				c8   <= 8'd0;
				part <= 2'd0;
				v0   <= b_dig ? {4'd0, b_val} : 8'd0;
				v1   <= 8'd0;
				v2   <= 8'd0;
			end else begin
				if (tpos != 4'd15) tpos <= tpos + 4'd1;
				if (fld == 2'd0 && tpos < 4'd4) kw <= {kw[23:0], b_uc};
				if (tpos == 4'd4) c4 <= b_uc;
				if (tpos == 4'd7) c7 <= b_uc;
				if (tpos == 4'd8) c8 <= b_uc;
				if (in_b == 8'h3A) begin
					if (part != 2'd2) part <= part + 2'd1;
				end else if (b_dig) begin
					case (part)
						2'd0:    v0 <= {v0[6:0], 1'b0} + {v0[4:0], 3'b0} + {4'd0, b_val};
						2'd1:    v1 <= {v1[6:0], 1'b0} + {v1[4:0], 3'b0} + {4'd0, b_val};
						default: v2 <= {v2[6:0], 1'b0} + {v2[4:0], 3'b0} + {4'd0, b_val};
					endcase
				end
			end
		end
	end

endmodule

`default_nettype wire
