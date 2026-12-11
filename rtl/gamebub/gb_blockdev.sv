// ============================================================================
// gb_blockdev.sv — MiSTer hps_io block devices for the Mac LC on Game Bub.
//
// On MiSTer the ARM side answers sd_rd/sd_wr by moving 512-byte sectors
// between the SD card and the core. Framework v1.1.0 gives Game Bub the same
// thing: core->host commands that read and write a file on the SD card at
// any offset (HostV0 FileGetSize/FileRead/FileWrite/FileFlush). The hard
// disk, the floppy and the CD-ROM are "on_demand" files (files.json): nothing is copied
// into SDRAM, there is no size limit beyond FAT32's, and writes reach the
// card while the Mac runs. Only the 512-byte PRAM image is still preloaded
// into SDRAM by the host and saved back at exit. Everything upstream —
// scsi.v, floppy_sd.v, the PRAM FSM — is unchanged.
//
// SLOTS (maclc_core numbering)   FILE (files.json)    SERVED FROM
//   0  SCSI ID 0 hard disk       0 Hard disk          host, on demand
//   2  PRAM save image           1 PRAM               SDRAM word $540000
//   6  internal floppy           2 Floppy             host, on demand
//   4  SCSI ID 3 CD-ROM          4 CD-ROM             host, on demand, read-only
//   1, 3, 5 (SCSI 1, Toolbox, CD changer) are never mounted.
// The floppy controller still copies the whole disk into its own SDRAM area
// (word $600000) through slot 6 when the floppy mounts.
//
// SECTOR BUFFER. A 2^BUF_AW x 32-bit block RAM, one port for the host (gb_host
// maps it at 0x2000_0000; the MCU writes FileRead data there and reads
// FileWrite data from there) and one for this module:
//   words [0, 2^(BUF_AW-1))      read cache: one FileRead of up to
//                                2^(BUF_AW-8) sectors from the requested LBA
//                                on (scsi.v asks for one sector at a time)
//   words 2^(BUF_AW-1) + [0,128) write buffer: one sector for FileWrite
// Host words hold file bytes in the host's packing, which gb_host detects
// from the ROM (host_le), exactly like the preloaded files.
//
// COMMANDS. One at a time, through the 0xF000_1000 registers in gb_host:
// load the opcode and parameters (cc_load), raise cc_request, wait for the
// host's done/error, take the results, drop cc_request, and wait for the
// framework to clear done/error. Writes are flushed (FileFlush) once the
// disks have been quiet for FLUSH_IDLE cycles; the host also persists them
// when the core exits.
//
// CD-ROM. The CD target (scsi.v CDROM=1 + cd_audio.sv) asks for three kinds
// of block, exactly as from MiSTer's Main (support/mac/mac_cdrom.cpp):
//   lba < 0x4000_0000           data: 512-byte pieces of the 2048-byte
//                               sectors of the disc's data track
//   lba = 0x7FFF_0000 + 0/1     the 1 KiB "MCDA" TOC blob
//   lba = 0x4000_0000 + disc    one whole 2352-byte CD-DA frame (1176 words
//                               in one sd_ack window; sd_buff_addr runs to
//                               1175 and the target takes bits [12:8] too)
// A plain 2048-byte image (.iso/.toast/.cdr) is served as the data track;
// the blob and audio windows read as zeros and cd_audio falls back to one
// data track. A .mcd file (scripts/make_cd_image.py, from a .cue/.bin)
// starts with the blob, which also says where the data track and the raw
// audio frames are in the file; it is read once at mount. Like Main, the
// CD is presented again ~60 s after the mount unless the Mac has read it
// (the AppleCD driver misses the early insertion).
//
// TRANSFER SHAPE, copied from sys/hps_io.sv (WIDE=1):
//   read  : sd_ack[n]=1, sd_buff_addr=0; per word: dout, then a one-cycle
//           sd_buff_wr, then sd_buff_addr+1; finally sd_ack[n]=0
//   write : sd_ack[n]=1, sd_buff_addr=0; per word: wait, sample
//           sd_buff_din[n], sd_buff_addr+1; finally sd_ack[n]=0
//   mount : one-cycle img_mounted[n] with img_size/img_readonly valid
// Data is {odd byte, even byte} like hps_io.
// ============================================================================
`default_nettype none

module gb_blockdev #(
	parameter integer VDNUM      = 7,
	parameter integer BUF_AW     = 11,            // sector buffer: 2^BUF_AW words
	parameter integer FLUSH_IDLE = 8_000_000,     // ~0.25 s at 32.5 MHz
	parameter [31:0]  CD_REPULSE = 32'd1_950_000_000   // ~60 s at 32.5 MHz
)(
	input  wire        clk,
	input  wire        reset,

	// ---- file table (gb_host): only the preloaded PRAM uses it ----
	input  wire  [3:0] file_present,
	input  wire        host_le,
	input  wire        mount_req,

	// ---- hps_io-shaped block devices (maclc_core) ----
	input  wire [VDNUM*32-1:0] sd_lba_flat,
	input  wire [VDNUM-1:0]    sd_rd,
	input  wire [VDNUM-1:0]    sd_wr,
	output reg  [VDNUM-1:0]    sd_ack,
	output reg  [12:0]         sd_buff_addr,
	output reg  [15:0]         sd_buff_dout,
	input  wire [VDNUM*16-1:0] sd_buff_din_flat,
	output reg                 sd_buff_wr,
	output reg  [VDNUM-1:0]    img_mounted,
	output reg  [63:0]         img_size,
	output reg                 img_readonly,

	// ---- SDRAM client for the PRAM image (eth_port_arb protocol) ----
	output reg         mem_req,
	output reg         mem_we,
	output reg  [23:0] mem_addr,
	output reg  [15:0] mem_din,
	input  wire        mem_ack,
	input  wire [15:0] mem_dout,

	// ---- core->host commands (HostV0.commandCore + gb_host's registers) ----
	output reg          cc_request,
	input  wire         cc_done,
	input  wire         cc_error,
	output reg          cc_load,          // pulse: copy cc_params to 0xF000_1000..
	output reg  [191:0] cc_params,        // {p5, p4, p3, p2, p1, opcode}
	input  wire  [95:0] cc_results,       // 0xF000_1000..08 as the host left them

	// ---- sector buffer, host port (gb_host, 0x2000_0000) ----
	input  wire              buf_en,
	input  wire              buf_we,
	input  wire [BUF_AW-1:0] buf_addr,
	input  wire [31:0]       buf_wdata,
	output reg  [31:0]       buf_rdata,

	output wire [31:0] dbg,               // {writes, reads}
	output wire [31:0] dbg_cc,            // {errors, 2'd0, state, commands}
	output wire [31:0] dbg_hd_size,
	output wire [31:0] dbg_fd_size
);

	localparam [2:0] SLOT_HD = 3'd0, SLOT_PRAM = 3'd2, SLOT_CD = 3'd4, SLOT_FLOPPY = 3'd6;
	localparam [1:0] FILE_PRAM = 2'd1;

	localparam [15:0] OP_FILE_GET_SIZE = 16'h0400;
	localparam [15:0] OP_FILE_READ     = 16'h0402;
	localparam [15:0] OP_FILE_WRITE    = 16'h0403;
	localparam [15:0] OP_FILE_FLUSH    = 16'h0404;

	localparam integer CACHE_LOG    = BUF_AW - 8;             // log2(cache sectors)
	localparam [13:0]  CACHE_BYTES  = 14'd512 << CACHE_LOG;
	localparam [31:0]  BUF_HOST     = 32'h2000_0000;
	localparam [31:0]  WBUF_HOST    = BUF_HOST + (32'd4 << (BUF_AW - 1));
	localparam [40:0]  SIZE_MAX     = 41'h1FF_FFFF_FE00;      // 2^32 sectors
	localparam [22:0]  FLUSH_WAIT   = FLUSH_IDLE;

	// Remote (on-demand) disks: index 0 = hard disk (file 0), 1 = floppy
	// (file 2), 2 = CD-ROM (file 4)
	localparam [1:0] R_HD = 2'd0, R_FD = 2'd1, R_CD = 2'd2;
	function [31:0] remote_file(input [1:0] ri);
		case (ri)
			R_FD:    remote_file = 32'd2;
			R_CD:    remote_file = 32'd4;
			default: remote_file = 32'd0;
		endcase
	endfunction

	// CD windows (Main_MiSTer support/mac/mac_cdrom.h)
	localparam [31:0] CD_AUDIO_BLK = 32'h4000_0000;
	localparam [15:0] CD_TOC_HI    = 16'h7FFF;     // blob at 0x7FFF_0000 + 0/1
	localparam [10:0] AUDIO_WORDS  = 11'd1176;     // one 2352-byte frame
	localparam [31:0] MAGIC_MCDA   = 32'h4144_434D; // "MCDA", little-endian
	localparam [31:0] MAGIC_GBCD   = 32'h4443_4247; // "GBCD"

	function [15:0] bswap(input [15:0] w);
		bswap = {w[7:0], w[15:8]};
	endfunction
	function [31:0] bswap32(input [31:0] w);
		bswap32 = {w[7:0], w[15:8], w[23:16], w[31:24]};
	endfunction

	// ---------------------------------------------------------------------
	// Sector buffer. Each half has one writer, so it is two simple
	// dual-port RAMs rather than one true dual-port RAM:
	//   read cache   : the host writes (FileRead), this module reads
	//   write buffer : this module writes, the host reads (FileWrite)
	// Host writes into the write-buffer half and host reads of the cache half
	// are not used by the protocol: they are dropped / return the write
	// buffer.
	// ---------------------------------------------------------------------
	// Block RAM is nearly full (see docs/BUILDING.md): the cache takes one
	// BRAM36, the small write buffer stays in LUTs.
	reg  [31:0]       cache_mem [0:(1 << (BUF_AW - 1)) - 1];
	(* ram_style = "distributed" *)
	reg  [31:0]       wbuf_mem  [0:127];
	reg               b_en, b_we;
	reg  [BUF_AW-1:0] b_addr;
	reg  [31:0]       b_wdata, b_rdata;
	always @(posedge clk)
		if (buf_en && buf_we && !buf_addr[BUF_AW-1]) cache_mem[buf_addr[BUF_AW-2:0]] <= buf_wdata;
	always @(posedge clk)
		if (b_en) b_rdata <= cache_mem[b_addr[BUF_AW-2:0]];
	always @(posedge clk)
		if (b_en && b_we) wbuf_mem[b_addr[6:0]] <= b_wdata;
	always @(posedge clk)
		if (buf_en) buf_rdata <= wbuf_mem[buf_addr[6:0]];

	// ---------------------------------------------------------------------
	// Disk state
	// ---------------------------------------------------------------------
	reg  [40:0] rsize [0:2];          // bytes, from FileGetSize at each mount
	reg  [2:0]  rpresent;
	reg  [1:0]  dirty;                // written since the last FileFlush (HD, floppy)

	// CD image layout (.mcd header, words 248..255 of the first KiB)
	reg         cd_mcd;               // a .mcd file; else a plain 2048-byte image
	reg  [31:0] cd_data_off, cd_data_len, cd_cap_blocks;
	reg  [31:0] cd_aud_off, cd_aud_lba0, cd_aud_frames;
	reg         cd_hdr_ok;
	reg  [3:0]  cd_hk;                // header word being read

	// Presenting the CD again (see the header)
	reg         rp_armed;
	reg  [31:0] rp_cnt;
	reg  [7:0]  cd_reads;             // data reads since the CD was presented

	reg         cache_valid;
	reg  [1:0]  cache_r;
	reg  [31:0] cache_lba;
	reg  [13:0] cache_len;            // valid bytes from cache_lba on

	// PRAM (SDRAM-backed): always one 512-byte sector when present.
	wire [40:0] pram_bytes = file_present[FILE_PRAM] ? 41'd512 : 41'd0;

	// What each slot presents. The CD's size is its data track (a .mcd may
	// say more, for an audio-only disc: scsi.v needs a non-zero capacity).
	function [40:0] slot_size(input [2:0] s);
		case (s)
			SLOT_HD:     slot_size = rpresent[R_HD] ? rsize[R_HD] : 41'd0;
			SLOT_FLOPPY: slot_size = rpresent[R_FD] ? rsize[R_FD] : 41'd0;
			SLOT_CD:     slot_size = !rpresent[R_CD] ? 41'd0 :
			                         cd_mcd ? {cd_cap_blocks, 9'd0} : rsize[R_CD];
			SLOT_PRAM:   slot_size = pram_bytes;
			default:     slot_size = 41'd0;
		endcase
	endfunction

	// ---------------------------------------------------------------------
	// Mount sequencer: present HD, PRAM, floppy, CD, one at a time. PRAM is
	// presented even when absent (size 0) so the PRAM FSM releases the boot
	// at once instead of waiting out its ~6 s backstop.
	// ---------------------------------------------------------------------
	reg        mount_pending = 1'b0;
	reg  [1:0] mount_idx;
	reg  [4:0] mount_gap;
	reg  [1:0] gs_idx;                // which remote disk FileGetSize is for

	function [2:0] mount_slot(input [1:0] k);
		case (k)
			2'd0:    mount_slot = SLOT_HD;
			2'd1:    mount_slot = SLOT_PRAM;
			2'd2:    mount_slot = SLOT_FLOPPY;
			default: mount_slot = SLOT_CD;
		endcase
	endfunction
	wire [2:0] cur_mount_slot = mount_slot(mount_idx);

	// ---------------------------------------------------------------------
	// Transfer engine
	// ---------------------------------------------------------------------
	localparam [5:0] S_IDLE = 6'd0, S_MOUNT = 6'd1, S_START = 6'd2,
	                 S_RD_MEM = 6'd3, S_RD_PUT = 6'd4, S_RD_WR = 6'd5, S_RD_INC = 6'd6,
	                 S_WR_WAIT = 6'd7, S_WR_MEM = 6'd8, S_WR_INC = 6'd9,
	                 S_MEM_DROP = 6'd10, S_MEM_GAP = 6'd11, S_END = 6'd12,
	                 S_DECODE = 6'd13, S_FETCH = 6'd14, S_FETCHED = 6'd15,
	                 S_BR_WAIT = 6'd16, S_BR_DATA = 6'd17, S_WB = 6'd18, S_WB_DONE = 6'd19,
	                 S_FLUSH_DONE = 6'd20, S_GS = 6'd21, S_GS_DONE = 6'd22,
	                 S_CC_ISSUE = 6'd23, S_CC_REQ = 6'd24, S_CC_WAIT = 6'd25, S_CC_DROP = 6'd26,
	                 S_DECODE2 = 6'd27, S_CDH = 6'd28, S_CDH_DONE = 6'd29,
	                 S_CDP_ADDR = 6'd30, S_CDP_WAIT = 6'd31, S_CDP_DATA = 6'd32;
	reg  [5:0]  st = S_IDLE;
	reg  [5:0]  st_after_mem;         // where to go once the SDRAM access retires
	reg  [5:0]  cc_ret;               // where to go once a host command retires
	reg  [2:0]  slot;
	reg         remote;               // slot is an on-demand disk ...
	reg  [1:0]  r;                    // ... and which (R_HD/R_FD/R_CD)
	reg         is_write;
	reg  [31:0] lba;
	reg         in_range;
	reg         rd_zero;              // read: the host failed us, return zeros
	reg  [10:0] word;                 // 0..255, or 0..1175 for a CD-DA frame
	// The request, decoded into a file range (S_DECODE)
	reg  [40:0] rq_off;               // file offset of the block
	reg  [40:0] rq_left;              // bytes of the file region from rq_off on
	reg         rq_aud;               // a 2352-byte CD-DA frame
	reg  [2:0]  wait_cnt;
	reg  [15:0] rd_word;
	reg  [31:0] wpack;                // write: the half word waiting for its pair
	reg  [2:0]  scan;                 // round-robin start
	reg  [15:0] cnt_rd, cnt_wr, cnt_cmd;
	reg  [7:0]  cnt_err;
	reg  [22:0] idle_cnt;

	reg  [31:0] cc_status, cc_r1, cc_r2;
	wire        cc_ok = (cc_status == 32'd0);

	wire [31:0] sd_lba    [0:VDNUM-1];
	wire [15:0] sd_buff_din [0:VDNUM-1];
	genvar gi;
	generate
		for (gi = 0; gi < VDNUM; gi = gi + 1) begin : g_unflat
			assign sd_lba[gi]      = sd_lba_flat[gi*32 +: 32];
			assign sd_buff_din[gi] = sd_buff_din_flat[gi*16 +: 16];
		end
	endgenerate

	// Pick the first requesting slot at or after `scan`.
	reg        pick_valid;
	reg  [2:0] pick;
	integer k;
	always @(*) begin
		pick_valid = 1'b0;
		pick       = 3'd0;
		for (k = VDNUM - 1; k >= 0; k = k - 1) begin
			if ((sd_rd[(scan + k) % VDNUM] || sd_wr[(scan + k) % VDNUM])) begin
				pick_valid = 1'b1;
				pick       = (scan + k) % VDNUM;
			end
		end
	end

	// Current request, derived
	wire [40:0] cur_size   = slot_size(slot);
	wire [40:0] cur_off    = {lba, 9'd0};
	wire [40:0] cur_left   = cur_size - cur_off;              // valid when in_range
	wire [31:0] cache_idx  = lba - cache_lba;                 // sector within the cache
	wire        cache_hit  = cache_valid && cache_r == r && lba >= cache_lba &&
	                         {cache_idx, 9'd0} < {27'd0, cache_len};
	wire [13:0] fetch_len  = rq_aud ? 14'd2352 :
	                         (rq_left > {27'd0, CACHE_BYTES}) ? CACHE_BYTES : rq_left[13:0];
	wire [9:0]  wb_len     = (cur_left > 41'd512) ? 10'd512 : cur_left[9:0];
	wire [10:0] last_word  = rq_aud ? AUDIO_WORDS - 11'd1 : 11'd255;
	// Byte offset of the current 16-bit word within the cached run, and the
	// host word that holds it (a CD-DA frame always starts the cache)
	wire [13:0] cache_byte = rq_aud ? {2'b00, word, 1'b0}
	                                : {cache_idx[CACHE_LOG-1:0], word[7:0], 1'b0};
	wire [BUF_AW-2:0] cache_hw = cache_byte[BUF_AW:2];

	// ---- decode a request into a file range ----
	// Hard disk / floppy: sector n at n*512 of the file. CD: see the header.
	wire        cd_toc   = lba[31:16] == CD_TOC_HI;
	wire        cd_aud   = lba[31:30] == 2'b01 && lba[29:26] != 4'hF;   // < 0x7C00_0000
	wire [31:0] aud_rel  = {2'b00, lba[29:0]};                         // disc LBA
	wire [31:0] aud_idx  = aud_rel - cd_aud_lba0;
	wire        aud_in   = cd_mcd && aud_rel >= cd_aud_lba0 && aud_idx < cd_aud_frames;
	// aud_idx * 2352 = aud_idx * (2048 + 256 + 32 + 16)
	wire [40:0] aud_off  = {9'd0, cd_aud_off} + {aud_idx, 11'd0} + {1'b0, aud_idx, 8'd0}
	                     + {4'b0, aud_idx, 5'd0} + {5'b0, aud_idx, 4'd0};
	wire [40:0] cdd_lim  = cd_mcd ? {9'd0, cd_data_len} : rsize[R_CD];
	wire [40:0] cdd_base = cd_mcd ? {9'd0, cd_data_off} : 41'd0;
	reg  [40:0] dec_off, dec_left;
	reg         dec_in, dec_aud;
	always @(*) begin
		dec_off  = cur_off;
		dec_left = cur_left;
		dec_in   = cur_off < cur_size;
		dec_aud  = 1'b0;
		if (r == R_CD) begin
			if (is_write) begin
				dec_in = 1'b0;                     // read-only
			end else if (cd_toc) begin
				dec_in   = cd_mcd && lba[15:1] == 15'd0;
				dec_off  = {31'd0, lba[0], 9'd0};
				dec_left = 41'd1024 - {31'd0, lba[0], 9'd0};
			end else if (cd_aud) begin
				dec_aud  = 1'b1;
				dec_in   = aud_in;
				dec_off  = aud_off;
				dec_left = 41'd2352;
			end else if (lba[31:30] == 2'b00) begin
				dec_in   = cur_off < cdd_lim;
				dec_off  = cdd_base + cur_off;
				dec_left = cdd_lim - cur_off;
			end else begin
				dec_in   = 1'b0;                   // other windows: zeros
			end
		end
	end
	// Which half of a host word holds 16-bit word `word` (see header)
	wire        sel_hi     = ~(word[0] ^ host_le);
	wire [15:0] din_h      = host_le ? sd_buff_din[slot] : bswap(sd_buff_din[slot]);
	wire [23:0] pram_addr  = 24'h540000 + {15'd0, word[7:0] ^ {7'd0, host_le}};
	wire [31:0] b_le32     = host_le ? b_rdata : bswap32(b_rdata);   // file bytes 0..3, LE

	task automatic issue(input [15:0] op, input [31:0] p1, input [31:0] p2,
	                     input [31:0] p3, input [31:0] p4, input [31:0] p5, input [5:0] ret);
		cc_params <= {p5, p4, p3, p2, p1, {16'd0, op}};
		cc_ret    <= ret;
		st        <= S_CC_ISSUE;
	endtask

	always @(posedge clk) begin
		if (reset) begin
			st            <= S_IDLE;
			sd_ack        <= {VDNUM{1'b0}};
			sd_buff_addr  <= 13'd0;
			sd_buff_wr    <= 1'b0;
			img_mounted   <= {VDNUM{1'b0}};
			img_size      <= 64'd0;
			img_readonly  <= 1'b0;
			mem_req       <= 1'b0;
			mount_pending <= 1'b0;
			scan          <= 3'd0;
			cnt_rd        <= 16'd0;
			cnt_wr        <= 16'd0;
			cnt_cmd       <= 16'd0;
			cnt_err       <= 8'd0;
			cc_request    <= 1'b0;
			cc_load       <= 1'b0;
			b_en          <= 1'b0;
			b_we          <= 1'b0;
			rpresent      <= 3'b000;
			rsize[0]      <= 41'd0;
			rsize[1]      <= 41'd0;
			rsize[2]      <= 41'd0;
			dirty         <= 2'b00;
			cd_mcd        <= 1'b0;
			rp_armed      <= 1'b0;
			rp_cnt        <= 32'd0;
			cd_reads      <= 8'd0;
			rq_aud        <= 1'b0;
			cache_valid   <= 1'b0;
			idle_cnt      <= 23'd0;
		end else begin
			img_mounted <= {VDNUM{1'b0}};
			sd_buff_wr  <= 1'b0;
			cc_load     <= 1'b0;
			b_en        <= 1'b0;
			b_we        <= 1'b0;
			if (mount_req) mount_pending <= 1'b1;
			if (rp_armed && rp_cnt != CD_REPULSE) rp_cnt <= rp_cnt + 32'd1;

			case (st)
			S_IDLE: begin
				if (mount_pending) begin
					// Ask the host for both disks' sizes, then present them.
					mount_pending <= 1'b0;
					cache_valid   <= 1'b0;
					rp_armed      <= 1'b0;
					gs_idx        <= R_HD;
					st            <= S_GS;
				end else if (rp_armed && rp_cnt == CD_REPULSE) begin
					// The CD again, unless the Mac has been reading it.
					rp_armed <= 1'b0;
					if (cd_reads <= 8'd8 && slot_size(SLOT_CD) != 0) begin
						img_mounted[SLOT_CD] <= 1'b1;
						img_size             <= {23'd0, slot_size(SLOT_CD)};
						img_readonly         <= 1'b1;
					end
				end else if (pick_valid) begin
					slot     <= pick;
					remote   <= (pick == SLOT_HD) || (pick == SLOT_FLOPPY) || (pick == SLOT_CD);
					r        <= (pick == SLOT_FLOPPY) ? R_FD : (pick == SLOT_CD) ? R_CD : R_HD;
					is_write <= !sd_rd[pick];
					lba      <= sd_lba[pick];
					scan     <= (pick == VDNUM - 1) ? 3'd0 : pick + 3'd1;
					idle_cnt <= 23'd0;
					st       <= S_DECODE;
				end else if (dirty != 2'b00) begin
					// Flush once the disks have been quiet for a while.
					if (idle_cnt == FLUSH_WAIT) begin
						idle_cnt <= 23'd0;
						if (dirty[0]) begin
							dirty[0] <= 1'b0;
							issue(OP_FILE_FLUSH, remote_file(R_HD), 0, 0, 0, 0, S_FLUSH_DONE);
						end else begin
							dirty[1] <= 1'b0;
							issue(OP_FILE_FLUSH, remote_file(R_FD), 0, 0, 0, 0, S_FLUSH_DONE);
						end
					end else begin
						idle_cnt <= idle_cnt + 23'd1;
					end
				end
			end

			S_DECODE: begin
				in_range <= dec_in;
				rq_off   <= dec_off;
				rq_left  <= dec_left;
				rq_aud   <= dec_aud;
				rd_zero  <= 1'b0;
				if (r == R_CD && !is_write && lba[31:30] == 2'b00 && cd_reads != 8'hFF)
					cd_reads <= cd_reads + 8'd1;
				st       <= S_DECODE2;
			end
			S_DECODE2: begin
				// CD-DA frames are not cached: each one is a FileRead.
				if (remote && !is_write && in_range && (rq_aud || !cache_hit))
					st <= S_FETCH;
				else
					st <= S_START;
			end

			// ---- mount ----
			S_GS: issue(OP_FILE_GET_SIZE, remote_file(gs_idx), 0, 0, 0, 0, S_GS_DONE);
			S_GS_DONE: begin
				// Not selected or not there: FileStatusErrInvalidFile. A size
				// past 2^32 sectors is clamped (scsi.v counts in 32 bits).
				rpresent[gs_idx] <= cc_ok && ({cc_r2, cc_r1} != 64'd0);
				rsize[gs_idx]    <= !cc_ok              ? 41'd0 :
				                    (cc_r2[31:9] != 0)  ? SIZE_MAX : {cc_r2[8:0], cc_r1};
				if (gs_idx != R_CD) begin
					gs_idx <= gs_idx + 2'd1;
					st     <= S_GS;
				end else begin
					cd_mcd <= 1'b0;
					if (cc_ok && ({cc_r2, cc_r1} >= 64'd1024))
						st <= S_CDH;               // look for a .mcd header
					else begin
						mount_idx <= 2'd0;
						mount_gap <= 5'd0;
						st        <= S_MOUNT;
					end
				end
			end

			// ---- CD: read the first KiB; a .mcd header says where things are ----
			S_CDH: begin
				cache_valid <= 1'b0;
				issue(OP_FILE_READ, remote_file(R_CD), BUF_HOST, 0, 0, 1024, S_CDH_DONE);
			end
			S_CDH_DONE: begin
				cd_hk     <= 4'd0;
				cd_hdr_ok <= cc_ok && cc_r1 == 32'd1024;
				st        <= S_CDP_ADDR;
			end
			// words: 0 "MCDA", then 248.. "GBCD", version, data_off, data_len,
			// capacity, audio_off, audio_lba0, audio_frames
			S_CDP_ADDR: begin
				b_en   <= 1'b1;
				b_addr <= (cd_hk == 4'd0) ? {BUF_AW{1'b0}} : {1'b0, 10'd247 + {6'd0, cd_hk}};
				st     <= S_CDP_WAIT;
			end
			S_CDP_WAIT: st <= S_CDP_DATA;
			S_CDP_DATA: begin
				case (cd_hk)
					4'd0: if (b_le32 != MAGIC_MCDA) cd_hdr_ok <= 1'b0;
					4'd1: if (b_le32 != MAGIC_GBCD) cd_hdr_ok <= 1'b0;
					4'd2: if (b_le32 != 32'd1)      cd_hdr_ok <= 1'b0;
					4'd3: cd_data_off   <= b_le32;
					4'd4: cd_data_len   <= b_le32;
					4'd5: begin
						cd_cap_blocks <= b_le32;
						if (b_le32 == 32'd0) cd_hdr_ok <= 1'b0;
					end
					4'd6: cd_aud_off    <= b_le32;
					4'd7: cd_aud_lba0   <= b_le32;
					default: cd_aud_frames <= b_le32;
				endcase
				if (cd_hk == 4'd8) begin
					cd_mcd    <= cd_hdr_ok;
					mount_idx <= 2'd0;
					mount_gap <= 5'd0;
					st        <= S_MOUNT;
				end else begin
					cd_hk <= cd_hk + 4'd1;
					st    <= S_CDP_ADDR;
				end
			end

			S_MOUNT: begin
				mount_gap <= mount_gap + 5'd1;
				if (mount_gap == 5'd0) begin
					if (slot_size(cur_mount_slot) != 0 || cur_mount_slot == SLOT_PRAM) begin
						img_mounted[cur_mount_slot] <= 1'b1;
						img_size     <= {23'd0, slot_size(cur_mount_slot)};
						img_readonly <= cur_mount_slot == SLOT_CD;
						if (cur_mount_slot == SLOT_CD) begin
							rp_armed <= 1'b1;
							rp_cnt   <= 32'd0;
							cd_reads <= 8'd0;
						end
					end
				end else if (mount_gap == 5'd31) begin
					if (mount_idx == 2'd3) st <= S_IDLE;
					else mount_idx <= mount_idx + 2'd1;
				end
			end

			// ---- read miss: fetch up to CACHE_BYTES from the LBA on ----
			S_FETCH: begin
				cache_valid <= 1'b0;
				issue(OP_FILE_READ, remote_file(r), BUF_HOST, rq_off[31:0],
				      {23'd0, rq_off[40:32]}, {18'd0, fetch_len}, S_FETCHED);
			end
			S_FETCHED: begin
				if (cc_ok && cc_r1 != 32'd0) begin
					cache_valid <= !rq_aud;
					cache_r     <= r;
					cache_lba   <= lba;
					cache_len   <= (cc_r1 > {18'd0, CACHE_BYTES}) ? CACHE_BYTES : cc_r1[13:0];
				end else begin
					rd_zero <= 1'b1;
					cnt_err <= cnt_err + 8'd1;
				end
				st <= S_START;
			end

			S_START: begin
				sd_ack[slot]     <= 1'b1;
				sd_buff_addr     <= 13'd0;
				word             <= 11'd0;
				wait_cnt         <= 3'd0;
				if (is_write) cnt_wr <= cnt_wr + 16'd1;
				else          cnt_rd <= cnt_rd + 16'd1;
				st               <= is_write ? S_WR_WAIT : S_RD_MEM;
			end

			// ---- read: SDRAM (PRAM) or the sector cache -> sd_buff ----
			S_RD_MEM: begin
				if (!in_range || rd_zero || (remote && cache_byte >= cache_len)) begin
					rd_word <= 16'd0;
					st      <= S_RD_PUT;
				end else if (remote) begin
					b_en   <= 1'b1;
					b_addr <= {1'b0, cache_hw};
					st     <= S_BR_WAIT;
				end else if (!mem_req) begin
					mem_req  <= 1'b1;
					mem_we   <= 1'b0;
					mem_addr <= pram_addr;
				end else if (mem_ack) begin
					mem_req      <= 1'b0;
					rd_word      <= host_le ? mem_dout : bswap(mem_dout);
					st_after_mem <= S_RD_PUT;
					st           <= S_MEM_DROP;
				end
			end
			S_BR_WAIT: st <= S_BR_DATA;       // block RAM samples b_addr on this edge
			S_BR_DATA: begin
				rd_word <= host_le ? (sel_hi ? b_rdata[31:16] : b_rdata[15:0])
				                   : bswap(sel_hi ? b_rdata[31:16] : b_rdata[15:0]);
				st      <= S_RD_PUT;
			end
			S_RD_PUT: begin
				sd_buff_dout <= rd_word;
				st           <= S_RD_WR;
			end
			S_RD_WR: begin
				sd_buff_wr <= 1'b1;
				st         <= S_RD_INC;
			end
			S_RD_INC: begin
				sd_buff_addr <= sd_buff_addr + 13'd1;
				word         <= word + 11'd1;
				st           <= (word == last_word) ? S_END : S_RD_MEM;
			end

			// ---- write: sd_buff -> SDRAM (PRAM) or the write buffer ----
			S_WR_WAIT: begin
				// give the consumer's (possibly registered) sd_buff_din time
				// to follow sd_buff_addr, as the slow HPS link always did
				wait_cnt <= wait_cnt + 3'd1;
				if (wait_cnt == 3'd4) st <= S_WR_MEM;
			end
			S_WR_MEM: begin
				if (!in_range) begin
					st <= S_WR_INC;
				end else if (remote) begin
					// Pair up 16-bit words into host words; store on the odd one.
					if (sel_hi) wpack[31:16] <= din_h;
					else        wpack[15:0]  <= din_h;
					if (word[0]) begin
						b_en    <= 1'b1;
						b_we    <= 1'b1;
						b_addr  <= {1'b1, {(BUF_AW-8){1'b0}}, word[7:1]};
						b_wdata <= sel_hi ? {din_h, wpack[15:0]} : {wpack[31:16], din_h};
					end
					st <= S_WR_INC;
				end else if (!mem_req) begin
					mem_req  <= 1'b1;
					mem_we   <= 1'b1;
					mem_addr <= pram_addr;
					mem_din  <= din_h;
				end else if (mem_ack) begin
					mem_req      <= 1'b0;
					st_after_mem <= S_WR_INC;
					st           <= S_MEM_DROP;
				end
			end
			S_WR_INC: begin
				sd_buff_addr <= sd_buff_addr + 13'd1;
				word         <= word + 11'd1;
				wait_cnt     <= 3'd0;
				st           <= (word == 11'd255) ? S_END : S_WR_WAIT;
			end

			// ---- SDRAM handshake tail (eth_port_arb wants ack low + 1) ----
			S_MEM_DROP: if (!mem_ack) st <= S_MEM_GAP;
			S_MEM_GAP:  st <= st_after_mem;

			S_END: begin
				sd_ack <= {VDNUM{1'b0}};
				// a few idle cycles so the consumer sees ack fall before we
				// look at its request lines again
				wait_cnt <= wait_cnt + 3'd1;
				if (wait_cnt == 3'd7)
					st <= (remote && is_write && in_range) ? S_WB : S_IDLE;
			end

			// ---- write-back: the sector goes to the card before the next
			// request is looked at, so a later read always sees it ----
			S_WB: begin
				if (cache_r == r) cache_valid <= 1'b0;
				issue(OP_FILE_WRITE, remote_file(r), WBUF_HOST, cur_off[31:0],
				      {23'd0, cur_off[40:32]}, {22'd0, wb_len}, S_WB_DONE);
			end
			S_WB_DONE: begin
				if (!cc_ok) cnt_err <= cnt_err + 8'd1;
				dirty[r[0]] <= 1'b1;
				st       <= S_IDLE;
			end

			S_FLUSH_DONE: begin
				if (!cc_ok) cnt_err <= cnt_err + 8'd1;
				st <= S_IDLE;
			end

			// ---- one core->host command ----
			S_CC_ISSUE: begin
				cc_load <= 1'b1;               // gb_host takes the parameters ...
				st      <= S_CC_REQ;
			end
			S_CC_REQ: begin
				cc_request <= 1'b1;            // ... before the host can see the request
				cnt_cmd    <= cnt_cmd + 16'd1;
				st         <= S_CC_WAIT;
			end
			S_CC_WAIT: if (cc_done || cc_error) begin
				// The host writes the results before it raises done.
				cc_status  <= cc_error ? 32'hFFFF_FFFF : cc_results[31:0];
				cc_r1      <= cc_results[63:32];
				cc_r2      <= cc_results[95:64];
				cc_request <= 1'b0;
				st         <= S_CC_DROP;
			end
			// The framework clears busy/done/error once request is low; the
			// next request must be a fresh rising edge (it raises the MCU's
			// coreRequest interrupt).
			S_CC_DROP: if (!cc_done && !cc_error) st <= cc_ret;

			default: st <= S_IDLE;
			endcase
		end
	end

	assign dbg         = {cnt_wr, cnt_rd};
	assign dbg_cc      = {cnt_err, 2'd0, st, cnt_cmd};
	assign dbg_hd_size = rsize[R_HD][31:0];
	assign dbg_fd_size = rsize[R_FD][31:0];

endmodule

`default_nettype wire
