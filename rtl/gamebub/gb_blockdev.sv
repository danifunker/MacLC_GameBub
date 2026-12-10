// ============================================================================
// gb_blockdev.sv — MiSTer hps_io block devices for the Mac LC on Game Bub.
//
// On MiSTer the ARM side answers sd_rd/sd_wr by moving 512-byte sectors
// between the SD card and the core. Framework v1.1.0 gives Game Bub the same
// thing: core->host commands that read and write a file on the SD card at
// any offset (HostV0 FileGetSize/FileRead/FileWrite/FileFlush). The hard
// disk and the floppy are "on_demand" files (files.json): nothing is copied
// into SDRAM, there is no size limit beyond FAT32's, and writes reach the
// card while the Mac runs. Only the 512-byte PRAM image is still preloaded
// into SDRAM by the host and saved back at exit. Everything upstream —
// scsi.v, floppy_sd.v, the PRAM FSM — is unchanged.
//
// SLOTS (maclc_core numbering)   FILE (files.json)    SERVED FROM
//   0  SCSI ID 0 hard disk       0 Hard disk          host, on demand
//   2  PRAM save image           1 PRAM               SDRAM word $540000
//   6  internal floppy           2 Floppy             host, on demand
//   1, 3, 4, 5 (SCSI 1, Toolbox, CD, CD changer) are never mounted.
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
	parameter integer FLUSH_IDLE = 8_000_000      // ~0.25 s at 32.5 MHz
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
	output wire [31:0] dbg_cc,            // {errors, 3'd0, state, commands}
	output wire [31:0] dbg_hd_size,
	output wire [31:0] dbg_fd_size
);

	localparam [2:0] SLOT_HD = 3'd0, SLOT_PRAM = 3'd2, SLOT_FLOPPY = 3'd6;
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

	// Remote (on-demand) disks: index 0 = hard disk (file 0), 1 = floppy (file 2)
	function [31:0] remote_file(input ri);
		remote_file = ri ? 32'd2 : 32'd0;
	endfunction

	function [15:0] bswap(input [15:0] w);
		bswap = {w[7:0], w[15:8]};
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
	reg  [40:0] rsize [0:1];          // bytes, from FileGetSize at each mount
	reg  [1:0]  rpresent;
	reg  [1:0]  dirty;                // written since the last FileFlush

	reg         cache_valid;
	reg         cache_r;
	reg  [31:0] cache_lba;
	reg  [13:0] cache_len;            // valid bytes from cache_lba on

	// PRAM (SDRAM-backed): always one 512-byte sector when present.
	wire [40:0] pram_bytes = file_present[FILE_PRAM] ? 41'd512 : 41'd0;

	function [40:0] slot_size(input [2:0] s);
		case (s)
			SLOT_HD:     slot_size = rpresent[0] ? rsize[0] : 41'd0;
			SLOT_FLOPPY: slot_size = rpresent[1] ? rsize[1] : 41'd0;
			SLOT_PRAM:   slot_size = pram_bytes;
			default:     slot_size = 41'd0;
		endcase
	endfunction

	// ---------------------------------------------------------------------
	// Mount sequencer: present HD, PRAM, floppy, one at a time. PRAM is
	// presented even when absent (size 0) so the PRAM FSM releases the boot
	// at once instead of waiting out its ~6 s backstop.
	// ---------------------------------------------------------------------
	reg        mount_pending = 1'b0;
	reg  [1:0] mount_idx;
	reg  [4:0] mount_gap;
	reg        gs_idx;                // which remote disk FileGetSize is for

	function [2:0] mount_slot(input [1:0] k);
		case (k)
			2'd0:    mount_slot = SLOT_HD;
			2'd1:    mount_slot = SLOT_PRAM;
			default: mount_slot = SLOT_FLOPPY;
		endcase
	endfunction
	wire [2:0] cur_mount_slot = mount_slot(mount_idx);

	// ---------------------------------------------------------------------
	// Transfer engine
	// ---------------------------------------------------------------------
	localparam [4:0] S_IDLE = 5'd0, S_MOUNT = 5'd1, S_START = 5'd2,
	                 S_RD_MEM = 5'd3, S_RD_PUT = 5'd4, S_RD_WR = 5'd5, S_RD_INC = 5'd6,
	                 S_WR_WAIT = 5'd7, S_WR_MEM = 5'd8, S_WR_INC = 5'd9,
	                 S_MEM_DROP = 5'd10, S_MEM_GAP = 5'd11, S_END = 5'd12,
	                 S_DECODE = 5'd13, S_FETCH = 5'd14, S_FETCHED = 5'd15,
	                 S_BR_WAIT = 5'd16, S_BR_DATA = 5'd17, S_WB = 5'd18, S_WB_DONE = 5'd19,
	                 S_FLUSH_DONE = 5'd20, S_GS = 5'd21, S_GS_DONE = 5'd22,
	                 S_CC_ISSUE = 5'd23, S_CC_REQ = 5'd24, S_CC_WAIT = 5'd25, S_CC_DROP = 5'd26;
	reg  [4:0]  st = S_IDLE;
	reg  [4:0]  st_after_mem;         // where to go once the SDRAM access retires
	reg  [4:0]  cc_ret;               // where to go once a host command retires
	reg  [2:0]  slot;
	reg         remote, r;            // slot is an on-demand disk, and which
	reg         is_write;
	reg  [31:0] lba;
	reg         in_range;
	reg         rd_zero;              // read: the host failed us, return zeros
	reg  [8:0]  word;                 // 0..256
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
	wire [13:0] fetch_len  = (cur_left > {27'd0, CACHE_BYTES}) ? CACHE_BYTES : cur_left[13:0];
	wire [9:0]  wb_len     = (cur_left > 41'd512) ? 10'd512 : cur_left[9:0];
	// Byte offset of the current 16-bit word within the cached run
	wire [13:0] cache_byte = {cache_idx[CACHE_LOG-1:0], word[7:0], 1'b0};
	// Which half of a host word holds 16-bit word `word` (see header)
	wire        sel_hi     = ~(word[0] ^ host_le);
	wire [15:0] din_h      = host_le ? sd_buff_din[slot] : bswap(sd_buff_din[slot]);
	wire [23:0] pram_addr  = 24'h540000 + {15'd0, word[7:0] ^ {7'd0, host_le}};

	task automatic issue(input [15:0] op, input [31:0] p1, input [31:0] p2,
	                     input [31:0] p3, input [31:0] p4, input [31:0] p5, input [4:0] ret);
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
			rpresent      <= 2'b00;
			rsize[0]      <= 41'd0;
			rsize[1]      <= 41'd0;
			dirty         <= 2'b00;
			cache_valid   <= 1'b0;
			idle_cnt      <= 23'd0;
		end else begin
			img_mounted <= {VDNUM{1'b0}};
			sd_buff_wr  <= 1'b0;
			cc_load     <= 1'b0;
			b_en        <= 1'b0;
			b_we        <= 1'b0;
			if (mount_req) mount_pending <= 1'b1;

			case (st)
			S_IDLE: begin
				if (mount_pending) begin
					// Ask the host for both disks' sizes, then present them.
					mount_pending <= 1'b0;
					cache_valid   <= 1'b0;
					gs_idx        <= 1'b0;
					st            <= S_GS;
				end else if (pick_valid) begin
					slot     <= pick;
					remote   <= (pick == SLOT_HD) || (pick == SLOT_FLOPPY);
					r        <= (pick == SLOT_FLOPPY);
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
							issue(OP_FILE_FLUSH, remote_file(1'b0), 0, 0, 0, 0, S_FLUSH_DONE);
						end else begin
							dirty[1] <= 1'b0;
							issue(OP_FILE_FLUSH, remote_file(1'b1), 0, 0, 0, 0, S_FLUSH_DONE);
						end
					end else begin
						idle_cnt <= idle_cnt + 23'd1;
					end
				end
			end

			S_DECODE: begin
				in_range <= (cur_off < cur_size);
				rd_zero  <= 1'b0;
				if (remote && !is_write && cur_off < cur_size && !cache_hit)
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
				if (gs_idx) begin
					mount_idx <= 2'd0;
					mount_gap <= 5'd0;
					st        <= S_MOUNT;
				end else begin
					gs_idx <= 1'b1;
					st     <= S_GS;
				end
			end
			S_MOUNT: begin
				mount_gap <= mount_gap + 5'd1;
				if (mount_gap == 5'd0) begin
					if (slot_size(cur_mount_slot) != 0 || cur_mount_slot == SLOT_PRAM) begin
						img_mounted[cur_mount_slot] <= 1'b1;
						img_size     <= {23'd0, slot_size(cur_mount_slot)};
						img_readonly <= 1'b0;
					end
				end else if (mount_gap == 5'd31) begin
					if (mount_idx == 2'd2) st <= S_IDLE;
					else mount_idx <= mount_idx + 2'd1;
				end
			end

			// ---- read miss: fetch up to CACHE_BYTES from the LBA on ----
			S_FETCH: begin
				cache_valid <= 1'b0;
				issue(OP_FILE_READ, remote_file(r), BUF_HOST, cur_off[31:0],
				      {23'd0, cur_off[40:32]}, {18'd0, fetch_len}, S_FETCHED);
			end
			S_FETCHED: begin
				if (cc_ok && cc_r1 != 32'd0) begin
					cache_valid <= 1'b1;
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
				word             <= 9'd0;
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
					b_addr <= {1'b0, cache_idx[CACHE_LOG-1:0], word[7:1]};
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
				word         <= word + 9'd1;
				st           <= (word == 9'd255) ? S_END : S_RD_MEM;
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
				word         <= word + 9'd1;
				wait_cnt     <= 3'd0;
				st           <= (word == 9'd255) ? S_END : S_WR_WAIT;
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
				dirty[r] <= 1'b1;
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
	assign dbg_cc      = {cnt_err, 3'd0, st, cnt_cmd};
	assign dbg_hd_size = rsize[0][31:0];
	assign dbg_fd_size = rsize[1][31:0];

endmodule

`default_nettype wire
