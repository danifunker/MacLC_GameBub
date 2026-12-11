// ============================================================================
// mcu_ondemand.svh — the Game Bub MCU's side of the core->host file commands
// (framework v1.1.0 HostV0: FileGetSize/FileSetSize/FileRead/FileWrite/
// FileFlush), for `include inside a testbench module.
//
// The including module provides:
//   clk_sys                       the framework clock
//   mem_read(a, q), mem_write(a, d)  HostV0.mem transactions (must not overlap)
//   host_be                       file byte packing of the 32-bit words
// and wires c2_req (the core's host_commandCore_request) to the DUT and
// c2_busy/c2_done/c2_error back to it.
//
// The channel is modelled on framework/.../HandheldTop.scala: the request's
// rising edge interrupts the MCU, which (after od_latency_ps) reads the
// opcode and parameters from 0xF000_1000.., moves the data over host.mem,
// writes the results back from 0xF000_1000, then sets done (or error).
// The framework clears busy/done/error while request is low.
//
// Files: od_open(id, path) backs a file id with an image on disk, read-only
// (writes land in an overlay, so the image is never modified);
// od_synth(id, size) backs it with a generated pattern (od_pattern). Ids
// with neither answer FileStatusErrInvalidFile, like an unselected file.
// ============================================================================

	wire        c2_req;
	reg         c2_busy = 1'b0, c2_done = 1'b0, c2_error = 1'b0;

	localparam integer OD_FILES = 7;
	integer     od_fd    [0:OD_FILES-1];
	longint     od_size  [0:OD_FILES-1];
	bit         od_synth_on [0:OD_FILES-1];
	bit [7:0]   od_ovl4 [longint];          // written bytes, file 4 (hard disk)
	bit [7:0]   od_ovl2 [longint];          // written bytes, file 2
	reg [7:0]   od_win  [0:65535];          // bytes of the current FileRead
	longint     od_latency_ps = 50_000_000; // 50 us per command
	longint     od_read_latency_ps = 0;     // extra, FileRead only (a far seek on the card)
	integer     od_n_size = 0, od_n_read = 0, od_n_write = 0, od_n_flush = 0, od_n_bad = 0;
	longint     od_bytes_read = 0, od_bytes_written = 0;
	bit         od_trace = 1'b0;

	initial begin : od_init
		integer i;
		for (i = 0; i < OD_FILES; i = i + 1) begin
			od_fd[i] = 0; od_size[i] = 0; od_synth_on[i] = 1'b0;
		end
		od_trace = $test$plusargs("od_trace");
	end

	task automatic od_open(input integer id, input string path);
		integer fd;
		fd = $fopen(path, "rb");
		if (fd == 0) begin
			$display("TB OD: cannot open %s", path);
			$finish;
		end
		void'($fseek(fd, 0, 2));
		od_size[id] = $ftell(fd);
		od_fd[id]   = fd;
		$display("TB OD: file %0d = %s (%0d bytes, on demand)", id, path, od_size[id]);
	endtask

	// Like the firmware's dependent_on_0 files: back `id` with `path` if it
	// exists, else leave it unselected (FileGetSize fails).
	task automatic od_try_open(input integer id, input string path);
		integer fd;
		fd = $fopen(path, "rb");
		if (fd == 0) begin
			$display("TB OD: file %0d = %s (not there)", id, path);
		end else begin
			$fclose(fd);
			od_open(id, path);
		end
	endtask

	function automatic [7:0] od_pattern(input integer id, input longint off);
		longint s;
		s = off * 64'd2654435761 + (off >> 9) * 64'd40503 + longint'(id) * 64'd977;
		od_pattern = s[31:24] ^ s[15:8] ^ s[7:0];
	endfunction

	task automatic od_synth(input integer id, input longint size);
		od_synth_on[id] = 1'b1;
		od_size[id]     = size;
		$display("TB OD: file %0d = generated pattern (%0d bytes, on demand)", id, size);
	endtask

	function automatic bit od_valid(input integer id);
		od_valid = (id >= 0 && id < OD_FILES) && (od_fd[id] != 0 || od_synth_on[id]);
	endfunction

	// What the card holds at byte `off` now (original image + overlay).
	// For file-backed images, `off` must be inside the window od_load read.
	longint od_win_base = 0;
	function automatic [7:0] od_byte(input integer id, input longint off);
		if (id == 4 && od_ovl4.exists(off))      od_byte = od_ovl4[off];
		else if (id == 2 && od_ovl2.exists(off)) od_byte = od_ovl2[off];
		else if (od_synth_on[id])                od_byte = od_pattern(id, off);
		else                                     od_byte = od_win[off - od_win_base];
	endfunction

	task automatic od_load(input integer id, input longint off, input integer n);
		integer got;
		od_win_base = off;
		if (od_fd[id] != 0 && n > 0) begin
			void'($fseek(od_fd[id], off, 0));
			got = $fread(od_win, od_fd[id], 0, n);
		end
	endtask

	task automatic od_store(input integer id, input longint off, input [7:0] b);
		if (id == 4)      od_ovl4[off] = b;
		else if (id == 2) od_ovl2[off] = b;
		else              od_n_bad = od_n_bad + 1;   // writes are only expected to disks
	endtask

	function automatic [31:0] od_pack(input [7:0] b0, input [7:0] b1, input [7:0] b2, input [7:0] b3);
		od_pack = host_be ? {b0, b1, b2, b3} : {b3, b2, b1, b0};
	endfunction

	initial begin : od_mcu
		reg [31:0] op, fid, p2, p3, p4, cnt, w, st, r1, r2;
		longint    off, n;
		integer    k, j;
		bit        err;
		forever begin
			@(posedge clk_sys);
			if (c2_req && !c2_busy && !c2_done && !c2_error) begin
				#(od_latency_ps);
				@(posedge clk_sys);
				c2_busy = 1'b1;
				mem_read(32'hF000_1000, op);
				mem_read(32'hF000_1004, fid);
				mem_read(32'hF000_1008, p2);
				mem_read(32'hF000_100C, p3);
				mem_read(32'hF000_1010, p4);
				mem_read(32'hF000_1014, cnt);
				if (op[15:0] == 16'h0402 && od_read_latency_ps > 0) #(od_read_latency_ps);
				st = 32'd0; r1 = 32'd0; r2 = 32'd0; err = 1'b0;
				case (op[15:0])
				16'h0400: begin   // FileGetSize(id) -> status, size lo, size hi
					od_n_size = od_n_size + 1;
					if (!od_valid(fid)) st = 32'd1;
					else {r2, r1} = od_size[fid];
				end
				16'h0402: begin   // FileRead(id, dest, off lo, off hi, count) -> status, n
					od_n_read = od_n_read + 1;
					off = {p4, p3};
					if (!od_valid(fid)) st = 32'd1;
					else begin
						n = (off >= od_size[fid]) ? 0 : od_size[fid] - off;
						if (n > cnt) n = cnt;
						if (n > 65536) begin st = 32'd3; n = 0; end
						od_load(fid, off, n);
						for (k = 0; k < n; k = k + 4) begin
							reg [7:0] b [0:3];
							for (j = 0; j < 4; j = j + 1)
								b[j] = (k + j < n) ? od_byte(fid, off + k + j) : 8'h00;
							mem_write(p2 + k, od_pack(b[0], b[1], b[2], b[3]));
						end
						r1 = n;
						od_bytes_read = od_bytes_read + n;
					end
				end
				16'h0403: begin   // FileWrite(id, src, off lo, off hi, count) -> status, n
					od_n_write = od_n_write + 1;
					off = {p4, p3};
					if (!od_valid(fid)) st = 32'd1;
					else begin
						n = cnt;
						for (k = 0; k < n; k = k + 4) begin
							mem_read(p2 + k, w);
							for (j = 0; j < 4 && k + j < n; j = j + 1)
								od_store(fid, off + k + j, host_be ? w[31 - 8*j -: 8] : w[8*j +: 8]);
						end
						if (off + n > od_size[fid]) od_size[fid] = off + n;
						r1 = n;
						od_bytes_written = od_bytes_written + n;
					end
				end
				16'h0404: begin   // FileFlush(id) -> status
					od_n_flush = od_n_flush + 1;
					if (!od_valid(fid)) st = 32'd1;
				end
				default: begin
					od_n_bad = od_n_bad + 1;
					err = 1'b1;
					$display("TB OD: unknown core->host opcode %08h", op);
				end
				endcase
				if (od_trace)
					$display("TB OD: op %04h file %0d dest %08h off %0d count %0d -> status %0d r1 %0d r2 %0d @%0t",
					         op[15:0], fid, p2, {p4, p3}, cnt, st, r1, r2, $time);
				mem_write(32'hF000_1000, st);
				mem_write(32'hF000_1004, r1);
				mem_write(32'hF000_1008, r2);
				@(posedge clk_sys);
				if (err) c2_error = 1'b1;
				c2_done = 1'b1;
				// The framework clears the flags while request is low.
				forever begin
					@(posedge clk_sys);
					if (!c2_req) break;
				end
				@(posedge clk_sys);
				c2_busy = 1'b0; c2_done = 1'b0; c2_error = 1'b0;
			end
		end
	end
